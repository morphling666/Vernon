#include "scene/scene.h"
#include "backends/OpenGL/opengl_window.h"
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

Scene::Scene(const std::string &name) : _name(name) {
    if (!name.length())
        _name = "Scene";
    active_camera = nullptr;
    render_context.scene = this;
    mesh_pass = std::make_shared<render::SurfaceMeshPass>(&render_context);
    mesh_manager = std::make_unique<render::MeshManager>();
    // use HDR, so use GL_RGBA16F and GL_FLOAT
    render::GLTexImage2D tex_image;
    tex_image.internalformat = GL_RGBA16F;
    tex_image.format = GL_RGBA;
    tex_image.type = GL_FLOAT;
    // tex_image.internalformat = GL_RGBA;
    // tex_image.format = GL_RGBA;
    // tex_image.type = GL_UNSIGNED_BYTE;
    tex_image.size = {_framebuffer.width(), _framebuffer.height()};
    // build pattern to intialize framebuffer
    std::vector<render::GLTextureParameter> params = {{GL_TEXTURE_MIN_FILTER, GL_LINEAR},
                                                      {GL_TEXTURE_MAG_FILTER, GL_LINEAR},
                                                      {GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE},
                                                      {GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE}};

    _framebuffer.attachTexture(tex_image, params, GL_COLOR_ATTACHMENT0)
        .attachRenderBuffer(GL_DEPTH24_STENCIL8, GL_DEPTH_STENCIL_ATTACHMENT)
        .build();
}

int Scene::width() const { return _framebuffer.width(); }

int Scene::height() const { return _framebuffer.height(); }

void Scene::resize(int width, int height) { _framebuffer.resize(width, height); }

void Scene::serialize(BinarySerializer &s) {
    // s << objects << object_to_index << current_object_ids;
    // s << cameras << camera_name_to_id << lights << light_name_to_id;
}

void Scene::deserialize(BinaryDeserializer &s) {
    s >> _name;
    s >> camera_name_to_id;
    // s >> lights;
    s >> light_name_to_id;
}

geometry::AxisAlignedBound3f Scene::getBoundBox() const { return bvh.getRootBoundBox(); }

void Scene::bvhRebuild() {
    bvh.clear();
    bvh.buildBVHTree(
        _objects.begin(), _objects.end(),
        [](auto it) {
            utils::BVHPrimitive prim;
            std::shared_ptr<Object> &obj = *it;
            prim.aabb = obj->axisAlignBoundBox();
            prim.centroid = obj->center();
            prim.ray_intersection = [obj](const geometry::Ray3f &ray, geometry::RayIntersectionf &intersection) {
                obj->rayIntersection(ray, intersection);
            };
            prim.region_selection = [obj](geometry::Frustum3f &region, geometry::ShapeRelationResult &relation,
                                          std::function<bool(geometry::ShapeRelation)> filter) {
                obj->regionSelection(region, relation, filter);
            };
            return prim;
        },
        utils::BVHTree::HLBVH);
}

void Scene::autoTune() {
    bvhRebuild();
    // auto-tune camera when scene change
    geometry::AxisAlignedBound3f aabb_orig = bvh.getRootBoundBox();
    geometry::AxisAlignedBound3f default_box(Eigen::Vector3f(-2.0, -2.0, -2.0), Eigen::Vector3f(2.0, 2.0, 2.0));
    aabb_orig.Union(default_box);
    for (auto &camera : cameras)
        camera->scaleViewRegion(aabb_orig.minVertex(), aabb_orig.maxVertex());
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
    if (object_to_index.count(obj.get())) {
        // promise no duplicate
        return;
    }
    ObjectId id = object_id_manager.allocateID();
    object_to_index[obj.get()] = Index{_objects.size(), id};
    _objects.emplace_back(obj);
    // if object has no name, use default name
    if (!obj->name().size())
        obj->name() = utils::format("Object {}", id);
    // obj_name_to_index[obj->name()] = index;
    utils::println("object id={}", id);

    mesh_pass->addObject(obj.get());
    mesh_manager->addObject(obj.get());
    // scene update handler
    if (auto_tune)
        autoTune();
    // broadcast event
    emit(AddObject{obj.get()});
}

std::optional<ObjectId> Scene::getObjectId(const Object *object) const {
    if (object_to_index.count(object)) {
        return object_to_index.at(object).id;
    }
    return std::nullopt;
}

void Scene::removeObject(Object *object, bool auto_tune) {
    // broadcast event
    emit(RemoveObject{object});
    // release resource
    auto &index = object_to_index[object];
    if (index.offset != _objects.size()) {
        // swap with last object
        object_to_index[_objects.back().get()].offset = index.offset;
        std::swap(_objects[index.offset], _objects.back());
    }
    // remove object from mesh manager
    mesh_manager->removeObject(object);

    object_to_index.erase(object);
    _objects.pop_back();
    object_id_manager.deallocateID(index.id);
    // scene update handler
    if (auto_tune)
        autoTune();
}

const std::vector<std::shared_ptr<Object>> &Scene::getObjects() const { return _objects; }

std::vector<std::shared_ptr<Object>> Scene::getRootObjects() const {
    std::vector<std::shared_ptr<Object>> roots;
    for (auto &obj : _objects) {
        if (!obj->parent())
            roots.emplace_back(obj);
    }
    return roots;
}

void Scene::addObjectGroup(const std::shared_ptr<ObjectGroup> &object_group) {
    if (object_group_to_index.count(object_group.get())) {
        // promise no duplicate
        return;
    }
    ObjectGroupId id = object_group_id_manager.allocateID();
    object_group_to_index[object_group.get()] = Index{_object_groups.size(), id};
    _object_groups.emplace_back(object_group);
    // if object has no name, use default name
    if (!object_group->name().size())
        object_group->name() = utils::format("Object Group {}", id);
    // add objects into scene
    for (auto &obj : object_group->objects()) {
        addObject(obj, false);
    }

    autoTune();
}

void Scene::removeObjectGroup(ObjectGroup *object_group) {
    auto &index = object_group_to_index[object_group];
    if (index.offset != _object_groups.size()) {
        // swap with last object
        object_group_to_index[_object_groups.back().get()].offset = index.offset;
        std::swap(_object_groups[index.offset], _object_groups.back());
    }
    // remove objects from scene
    for (auto &obj : object_group->objects()) {
        removeObject(obj.get(), false);
    }
    object_group_to_index.erase(object_group);
    _object_groups.pop_back();
    object_group_id_manager.deallocateID(index.id);

    autoTune();
}

ObjectGroup *Scene::packToGroup(const std::vector<std::shared_ptr<Object>> &objects, std::string group_name) {
    std::shared_ptr<ObjectGroup> group = std::make_shared<ObjectGroup>(std::move(group_name));
    for (auto &obj : objects) {
        group->packIntoGroup(obj);
    }
    addObjectGroup(group);
    return group.get();
}

const std::vector<std::shared_ptr<ObjectGroup>> &Scene::getObjectGroups() const { return _object_groups; }

int Scene::loadObject(const std::string &objPath, objectType type) {
    std::ifstream file(objPath);
    if (!file.is_open()) {
        VLogging.getLogger("Scene").VWarning("object file {} open failed", objPath);
        return -1;
    }
    file.close();
    if (type == POLY_MESH) {
        std::shared_ptr<Object> obj = std::make_shared<Object>();
        obj->addGeometry<geometry::PolygonMesh>(objPath);
        addObject(obj);
    } else if (type == POINTS_CLOUD) {
        std::shared_ptr<Object> obj = std::make_shared<Object>();
        obj->addGeometry<geometry::PolygonMesh>()->reconstructMesh(objPath);
        addObject(obj);
    }
    return 0;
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
    VernonOpenGLBackend.glViewport(0, 0, _framebuffer.width(), _framebuffer.height());
    _framebuffer.bind();
    VernonOpenGLBackend.glEnable(GL_DEPTH_TEST);
    // VernonOpenGLBackend.glEnable(GL_CULL_FACE);
    VernonOpenGLBackend.glEnable(GL_BLEND);
    VernonOpenGLBackend.glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    VernonOpenGLBackend.glClearColor(0.f, 0.f, 0.f, 1.0f);
    VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    // faceCulling(active_camera->getViewField());
    render_graph.render();
    if (tetra) {
        std::cout << "render tetra" << std::endl;
        tetra->render(active_camera.get());
    }
    _framebuffer.unbind();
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
    // utils::println("near plane={}", region.near_plane);
    // utils::println("far plane={}", region.far_plane);
    // utils::println("left plane={}", region.left_plane);
    // utils::println("right plane={}", region.right_plane);
    // utils::println("top plane={}", region.top_plane);
    // utils::println("bottom plane={}", region.bottom_plane);
    geometry::Frustum3f rg = region;
    geometry::FaceRelationResult relations;
    std::function<bool(geometry::ShapeRelation)> filter = [](geometry::ShapeRelation rel) {
        return (rel == geometry::ShapeRelation::Contain || rel == geometry::ShapeRelation::Intersect);
    };
    bvh.regionSelect(rg, relations, filter);
    // utils::println("object size={}", relations.obj_name.size());
    // int face_size = relations.face_id.size();
    // for (int i = 0; i < face_size; ++i) {
    //     culling_faces[relations.names[i]].insert(relations.face_id[i]);
    //     VLogging.getLogger("ModelEditor").VDebug("selected face id={}", relations.face_id[i]);
    // }
}

Scene::~Scene() {}

} // namespace vernon
