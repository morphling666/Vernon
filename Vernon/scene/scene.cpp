#include "scene/scene.h"
#include "logger/logger.h"
#include "render/pass/render_group.h"

#include <fstream>

namespace vernon {

void BRDF::setScene(Scene *s) { scene = s; }

float BRDF::computeSpecular(Eigen::Vector3f &normal, Eigen::Vector3f &middle, geometry::Ray3f &ray) {
    float specular = pow(middle.dot(normal), 10.0);
    if (specular < 0.0)
        return 0.0;
    geometry::RayIntersectionf sect;
    scene->rayIntersect(ray, sect);
    if (sect.is_hit)
        return 0.0;
    return specular;
}

float BRDF::computeDiffuse(Eigen::Vector3f &normal, geometry::Ray3f &ray) {
    float diffuse = ray.direction().dot(normal);
    if (diffuse < 0.0)
        return 0.0;
    //    Intersection sect = scene->rayIntersect(ray);
    //    if(sect.is_hit) {
    //        return 0.0f;
    //    }
    return diffuse;
}

Scene::Scene(std::string name) : name_(std::move(name)) {
    if (!name_.length()) {
        name_ = "Scene";
    }
    active_camera = nullptr;
    render_context_.scene = this;
    mesh_pass_ = std::make_shared<render::SurfaceMeshPass>();
    // use HDR, so use GL_RGBA16F and GL_FLOAT
    render::GLTexImage2D tex_image;
    tex_image.internalformat = GL_RGBA16F;
    tex_image.format = GL_RGBA;
    tex_image.type = GL_FLOAT;
    // tex_image.internalformat = GL_RGBA;
    // tex_image.format = GL_RGBA;
    // tex_image.type = GL_UNSIGNED_BYTE;
    tex_image.size = {framebuffer_.width(), framebuffer_.height()};
    // build pattern to intialize framebuffer
    std::vector<render::GLTextureParameter> params = {{GL_TEXTURE_MIN_FILTER, GL_LINEAR},
                                                      {GL_TEXTURE_MAG_FILTER, GL_LINEAR},
                                                      {GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE},
                                                      {GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE}};

    framebuffer_.attachTexture(tex_image, params, GL_COLOR_ATTACHMENT0)
        .attachRenderBuffer(GL_DEPTH24_STENCIL8, GL_DEPTH_STENCIL_ATTACHMENT)
        .build();
}

int Scene::width() const { return framebuffer_.width(); }

int Scene::height() const { return framebuffer_.height(); }

void Scene::resize(int width, int height) { framebuffer_.resize(width, height); }

void Scene::serialize(BinarySerializer &s) {
    // s << objects << object_to_index << current_object_ids;
    // s << cameras << camera_name_to_id << lights << light_name_to_id;
}

void Scene::deserialize(BinaryDeserializer &s) {
    s >> name_;
    s >> camera_name_to_id;
    // s >> lights;
    s >> light_name_to_id;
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
    // Build bvh of scene
    bvh_.buildBVHTree(
        flatten_components_.begin(), flatten_components_.end(),
        [](auto iter) {
            utils::BVHPrimitive prim;
            Primitive3f *comp = iter->first;
            return getBVHPrimitive(comp);
        },
        utils::BVHTree::HLBVH);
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
    ObjectId id = object_id_manager_.allocateID();
    object_to_index_[obj.get()] = Index{objects_.size(), id};
    objects_.emplace_back(obj);
    // if object has no name, use default name
    if (!obj->name().size())
        obj->name() = utils::format("Object {}", id);

    utils::println("object id={}", id);
    addFlattenComponents(obj.get());

    mesh_pass_->addObject(obj.get());
    // scene update handler
    if (auto_tune) {
        autoTune();
    }
    // broadcast event
    emit(AddObject{obj.get()});
}

std::optional<ObjectId> Scene::getObjectId(const Object *object) const {
    if (object_to_index_.count(object)) {
        return object_to_index_.at(object).id;
    }
    return std::nullopt;
}

void Scene::removeObject(Object *object, bool auto_tune) {
    // broadcast event
    emit(RemoveObject{object});
    // release resource
    auto &index = object_to_index_[object];
    if (index.offset != objects_.size()) {
        // swap with last object
        object_to_index_[objects_.back().get()].offset = index.offset;
        std::swap(objects_[index.offset], objects_.back());
    }

    removeFlattenComponents(object);
    mesh_pass_->removeObject(object);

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
            comp, this,
            [this, comp](const Primitive3f::TransformUpdate &event) { bvh_.refitOne(getBVHPrimitive(comp)); });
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
    geometry::PolygonMesh *poly = new geometry::PolygonMesh(vernon_base_dir + "models/Nefertiti_face.obj");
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

void Scene::render() {
    // render_graph.update();
    VernonOpenGLBackend.glViewport(0, 0, framebuffer_.width(), framebuffer_.height());
    framebuffer_.bind();
    VernonOpenGLBackend.glEnable(GL_DEPTH_TEST);
    // VernonOpenGLBackend.glEnable(GL_CULL_FACE);
    VernonOpenGLBackend.glEnable(GL_BLEND);
    VernonOpenGLBackend.glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    VernonOpenGLBackend.glClearColor(0.f, 0.f, 0.f, 1.0f);
    VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    // faceCulling(active_camera->getViewField());
    render_graph_.render();
    if (tetra) {
        std::cout << "render tetra" << std::endl;
        tetra->render(active_camera.get());
    }
    framebuffer_.unbind();
    // World::currentWorld()->manager()->getComponent<physics::kinematics::Skeleton>(robot_entity).render(this);
    // int width = 2 * current_window->width();
    // int height = 2 * current_window->height();
    // void *pixels = malloc(width * height * 4);
    // glReadPixels(0, 0, width, height, GL_BGRA, GL_UNSIGNED_BYTE, pixels);
    // dumpScreenPixels(width, height, GL_BGRA, pixels);
    // free(pixels);
    // ++render_num;
}

int render_num = 0;

void Scene::dumpScreenPixels(int width, int height, GLenum format, void *pixels) {
    utils::dumpPixelToFile("runtime_frames/screen" + std::to_string(render_num) + ".jpg", width, height, pixels);
}

// void Scene::animationPlay(float ts) {
//     if (animation)
//         animation->update(ts);
// }

void Scene::faceCulling(const geometry::Frustum3f &region) {
    /// TODO: only cull on mesh level, not face level because of overhead in non-compute shader device
    // geometry::Frustum3f rg = region;
    // geometry::FaceRelationResult relations;
    // std::function<bool(geometry::ShapeRelation)> filter = [](geometry::ShapeRelation rel) {
    //     return (rel == geometry::ShapeRelation::Contain || rel == geometry::ShapeRelation::Intersect);
    // };
    // bvh_.regionSelect(rg, relations, filter);
}

Scene::~Scene() {}

} // namespace vernon
