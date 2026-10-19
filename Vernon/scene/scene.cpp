#include "scene/scene.h"
#include "logger/logger.h"
#include "render/pass/render_group.h"
#include "render/texture/texture_storage.h"

namespace vernon {

Scene::Scene(std::string name)
    : name_(std::move(name)), render_target_(render::defaultResidentStorage()),
      display_target_(render::defaultResidentStorage()) {
    if (!name_.length()) {
        name_ = "Scene";
    }
    active_camera = nullptr;
    render_context_.scene = this;

    renderers_.emplace_back(std::make_unique<render::SurfaceMeshRenderer>());
    render::Texture2DDescriptor descriptor;
    descriptor.format = render::TextureFormat::RGBA16Float;
    descriptor.usage =
        render::TextureUsage::Sampled | render::TextureUsage::ColorAttachment | render::TextureUsage::TransferSource;
    descriptor.size = {render_target_.width(), render_target_.height()};
    render::SamplerDescriptor2D sampler;
    sampler.address_modes = {render::SamplerAddressMode::ClampToEdge, render::SamplerAddressMode::ClampToEdge};
    render::Texture2DDescriptor depth_descriptor;
    depth_descriptor.size = descriptor.size;
    depth_descriptor.format = render::TextureFormat::D32FloatS8UInt;
    depth_descriptor.usage = render::TextureUsage::Sampled | render::TextureUsage::DepthStencilAttachment |
                             render::TextureUsage::TransferSource;
    auto attached = render_target_.attachColor(0, descriptor, sampler);
    if (!attached) {
        VERNON_PANIC("Failed to create Scene color target: {}", attached.unwrap_err());
    }
    attached = render_target_.attachDepth(depth_descriptor);
    if (!attached) {
        VERNON_PANIC("Failed to create Scene depth target: {}", attached.unwrap_err());
    }
    render::Texture2DDescriptor display_descriptor = descriptor;
    display_descriptor.format = render::TextureFormat::RGBA8UNorm;
    attached = display_target_.attachColor(0, display_descriptor, sampler);
    if (!attached) {
        VERNON_PANIC("Failed to create Scene display target: {}", attached.unwrap_err());
    }
}

int Scene::width() const { return static_cast<int>(render_target_.width()); }

int Scene::height() const { return static_cast<int>(render_target_.height()); }

void Scene::resize(int width, int height) {
    if (width <= 0 || height <= 0) {
        VERNON_PANIC("Scene render target extent must be positive");
    }
    auto resized = render_target_.resize(static_cast<u32>(width), static_cast<u32>(height));
    if (!resized) {
        VERNON_PANIC("Failed to resize Scene render target: {}", resized.unwrap_err());
    }
    resized = display_target_.resize(static_cast<u32>(width), static_cast<u32>(height));
    if (!resized) {
        VERNON_PANIC("Failed to resize Scene display target: {}", resized.unwrap_err());
    }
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

render::SurfaceMeshRenderer *Scene::getMeshRenderer() {
    return static_cast<render::SurfaceMeshRenderer *>(renderers_[0].get());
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
    // prt
    /* if (obj->trait != VOXEL_MESH) {
        unordered_map<int, HalfEdgeVertex *> &vertex = dynamic_pointer_cast<PolygonMesh>(obj)->getVertices();
        BRDF brdf;
        brdf.setScene(this);
        light_transport_coeff[obj.get()] = prt.PrecomputeLightTransportSH(vertex, brdf);
        dynamic_pointer_cast<PolygonMesh>(obj)->updateRenderBuffer(AMBIENT_UPDATE);
    }*/
    // prt.PrecomputeGlossyLightTransportSH(normals, vertex, brdf);
    // light_transport_coeff[obj->get_mesh()] = prt.evalLightTransport(normals,
    // vertex, camera.position);
}

void Scene::addObject(const std::shared_ptr<Object> &obj, bool auto_tune) {
    if (object_to_index_.count(obj.get())) {
        // promise no duplicate
        return;
    }
    /// TODO: add complete logic to visible, current only use one chunk
    if (!visible_chunks_.chunks_.size()) {
        visible_chunks_.chunks_.emplace_back();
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
    // update aabb and version
    visible_chunks_.chunks_.back().aabb = getBoundBox();
    ++visible_chunks_.version;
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
    // update aabb and version
    visible_chunks_.chunks_.back().aabb = getBoundBox();
    ++visible_chunks_.version;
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
        // add to instance renderer
        getMeshRenderer()->addSurfaceMeshComponent(comp);
        // add to visible chunk
        ComponentChunk &chunk = visible_chunks_.chunks_.back();
        chunk.components_.insert(comp);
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
        // remove from instance renderer
        getMeshRenderer()->removeSurfaceMeshComponent(comp);

        flatten_components_.erase(comp);
        ComponentChunk &chunk = visible_chunks_.chunks_.back();
        chunk.components_.erase(comp);
    });
    // recursive build
    for (auto *sub_obj : obj->objects()) {
        removeFlattenComponents(sub_obj);
    }
}

void tetrahedronTest(std::unique_ptr<geometry::Delaunay::Delaunay3D> &tetra) {
    //    std::random_device rd;
    //    std::mt19937 gen(rd());
    //    std::uniform_real_distribution<> dist1(0, 2);
    //    std::uniform_real_distribution<> dist2(-1, 1);
    //    const int point_size = 100;
    //    std::vector<Eigen::Vector3f> points;
    //    for (int i = 0; i < point_size; i++) {
    //        float x = dist2(gen);
    //        float y = dist1(gen);
    //        float z = dist2(gen);
    //        // float y = rand() % 256 / 128.0;
    //        // float x = 2 * (rand() % 256 / 256.0) - 1;
    //        // float z = 2 * (rand() % 256 / 256.0) - 1;
    //        points.emplace_back(Eigen::Vector3f(x, y, z));
    //    }
    //    tetra = std::make_unique<Delaunay::Delaunay3D>(points.begin(), points.end());
    //    tetra->tetrahedralize();
    //    PolygonMesh *mesh = new PolygonMesh(vernon_base_dir + "models/Nefertiti_face.obj");
    //    std::unordered_map<int, HalfEdgeVertex *> &vertices = mesh->getVertices();
    //    std::vector<Eigen::Vector3f> points;
    //    for (auto it = vertices.begin(); it != vertices.end(); ++it) {
    //        points.emplace_back(it->second->position);
    //    }
    //    tetra = std::make_unique<Delaunay::Delaunay3D>(points.begin(), points.end());
    //    tetra->tetrahedralize();
    tetra = std::make_unique<geometry::Delaunay::Delaunay3D>();
    // PolygonMesh *poly = new PolygonMesh(vernon_base_dir + "models/Bunny_head.obj");
    // PolygonMesh *poly = new PolygonMesh(vernon_base_dir + "models/bunny.obj");
    geometry::PolygonMesh *poly =
        new geometry::PolygonMesh(vernon_base_dir + "assets/tests/models/obj/nefertiti_face/Nefertiti_face.obj");
    *tetra << *poly;
}

void terrainTest(Scene *scene) {
    std::shared_ptr<Terrain> terrain = std::make_shared<Terrain>(300, 300, 20);
    terrain->generate();
    scene->addObject(terrain);
}

void Scene::initScene() {
    // render::registerRenderPasses();
    // test tetrahedron
    // tetrahedronTest(tetra);
    // terrain generating
    // terrainTest(terrain, this);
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

void Scene::genLOD(int level) {}

Scene::~Scene() {}

} // namespace vernon
