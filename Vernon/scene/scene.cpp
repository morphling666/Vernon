#include "scene/scene.h"
#include "backends/OpenGL/opengl_window.h"
#include "logger/logger.h"

#include <fstream>

namespace Vernon {

void BRDF::setScene(Scene *s) { scene = s; }

float BRDF::computeSpecular(Eigen::Vector3f &normal, Eigen::Vector3f &middle, Geometry::Ray3f &ray) {
    float specular = pow(middle.dot(normal), 10.0);
    if (specular < 0.0)
        return 0.0;
    Geometry::Intersection sect;
    scene->rayIntersect(ray, sect);
    if (sect.is_hit)
        return 0.0;
    return specular;
}

float BRDF::computeDiffuse(Eigen::Vector3f &normal, Geometry::Ray3f &ray) {
    float diffuse = ray.direction.dot(normal);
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
    renderMode = ENABLE_FACE;
    enableGlobalIllumination = false;
    active_camera = nullptr;
    // use HDR, so use GL_RGBA16F and GL_FLOAT
    Render::GLTexImage2D tex_image;
    tex_image.internalformat = GL_RGBA16F;
    tex_image.format = GL_RGBA;
    tex_image.type = GL_FLOAT;
    // tex_image.internalformat = GL_RGBA;
    // tex_image.format = GL_RGBA;
    // tex_image.type = GL_UNSIGNED_BYTE;
    tex_image.size = {_framebuffer.width(), _framebuffer.height()};
    // build pattern to intialize framebuffer
    std::vector<Render::GLTextureParameter> params = {{GL_TEXTURE_MIN_FILTER, GL_LINEAR},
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
    s << _name << renderMode;
    // s << render_view << enableGlobalIllumination;
    // s << objects << object_to_index << current_object_ids;
    // s << cameras << camera_name_to_id << lights << light_name_to_id;
}

void Scene::deserialize(BinaryDeserializer &s) {
    s >> _name;
    s >> renderMode;
    // s >> render_view;
    // s >> enableGlobalIllumination;
    // s >> objects;
    // s >> object_to_index;
    // s >> current_object_ids;
    s >> object_to_group;
    // s >> current_group_ids;
    // s >> cameras;
    s >> camera_name_to_id;
    // s >> lights;
    s >> light_name_to_id;
}

void Scene::bvhRebuild() {
    bvh.clear();
    // bvh.buildBVHTree(
    //     objects.begin(), objects.end(), [](auto it) { return it->second.get(); }, objects.size(),
    //     Utils::BVHTree::HLBVH);
    bvh.buildBVHTree(
        singleton_object.begin(), singleton_object.end(),
        [](auto it) {
            Utils::BVHPrimitive prim;
            std::shared_ptr<Geometry::Object> &obj = *it;
            prim.aabb = &(obj->axisAlignBoundBox());
            prim.centroid = &(obj->centroid());
            prim.ray_intersection = [obj](const Geometry::Ray3f &ray, Geometry::Intersection &intersection) {
                obj->rayIntersection(ray, intersection);
            };
            prim.region_selection = [obj](Geometry::ViewField &region, Geometry::SurfaceRelation &relation,
                                          std::function<bool(Geometry::SurfaceRelationType)> filter) {
                obj->regionSelection(region, relation, filter);
            };
            return prim;
        },
        Utils::BVHTree::HLBVH);
}

void Scene::objectUpdate() { bvhRebuild(); }

void Scene::removeObjectById(ObjectId object_id) {
    if (singleton_object.hasItem(object_id)) {
        // int index = object_to_index[obj];
        // system.deleteNode(objects[index]);
        singleton_object.deleteItem(object_id);
        // object_to_index.erase(obj);
        object_to_group.erase(object_id);
        // object_id_manager.deallocateID(index);
        // hierarchy.deleteNode(object_id);
        // current_object_ids.erase(index);
        Utils::print("delete object id={}\n", index);
    }
}

void Scene::removeObjectByName(const std::string &name) {
    if (obj_name_to_index.count(name)) {
        removeObjectById(obj_name_to_index[name]);
    }
}

ObjectId Scene::addObject(const std::shared_ptr<Geometry::Object> &obj) {
    ObjectId index = singleton_object.addItem(obj);
    // if object has no name, use default name
    if (!obj->name().size())
        obj->name() = Utils::format("Object {}", index);
    obj_name_to_index[obj->name()] = index;
    Utils::print("allocate object id={}\n", index);
    // scene update handler
    bvhRebuild();
    Geometry::BoundBox3f aabb_orig = bvh.getRootBoundBox();
    Geometry::BoundBox3f default_box(Eigen::Vector3f(-2.0, -2.0, -2.0), Eigen::Vector3f(2.0, 2.0, 2.0));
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
    return index;
}

std::vector<std::shared_ptr<Geometry::Object>> Scene::rootObjects() {
    // bvh rebuild
    std::vector<std::shared_ptr<Geometry::Object>> objs;
    // visit singleton objects
    for (auto &singleton : singleton_object) {
        if (singleton->parent() == nullptr)
            objs.emplace_back(singleton);
    }
    // visit group objects
    for (auto &group : group_object) {
        if (group->parent() == nullptr)
            objs.emplace_back(group);
    }
    return objs;
}

std::unordered_set<int> Scene::getObjectInGroup(int group_id) {
    std::unordered_set<int> obj_ids;
    if (group_object.hasItem(group_id)) {
        std::shared_ptr<Geometry::Object> group = group_object.getItem(group_id);
        for (auto &child : group->children()) {
            if (auto obj = dynamic_cast<Geometry::Object *>(child)) {
                obj_ids.insert(obj_name_to_index[obj->name()]);
            }
        }
    }
    return obj_ids;
}

void Scene::packIntoGroup(std::shared_ptr<Geometry::Object> &group, int object_id) {
    if (singleton_object.hasItem(object_id)) {
        group->addPrimitive(singleton_object.getItem(object_id));
    }
}

void Scene::unPackFromGroup(std::shared_ptr<Geometry::Object> &group, int object_id) {
    if (singleton_object.hasItem(object_id)) {
        group->removePrimitive(singleton_object.getItem(object_id));
    }
}

int Scene::packToGroup(std::unordered_set<int> &object_id_set) {
    if (!object_id_set.size())
        return -1;
    std::shared_ptr<Geometry::Object> group = std::make_shared<Geometry::Object>();
    ObjectGroupId group_id = group_object.addItem(group);
    group->name() = Utils::format("ObjectGroup {}", group_id);
    group_name_to_index[group->name()] = group_id;
    for (auto &id : object_id_set) {
        // if object already in another group, unpack from that group, then pack into current group
        if (object_to_group.count(id) && object_to_group[id] != group_id) {
            unPackFromGroup(group_object.getItem(object_to_group[id]), id);
        }
        packIntoGroup(group, id);
        object_to_group[id] = group_id;
    }
    return group_id;
}

void Scene::unpackGroup(int group_id) {
    if (group_object.hasItem(group_id)) {
        auto group = group_object.getItem(group_id);
        group->removeAllPrimitive();
        group_name_to_index.erase(group->name());
        group_object.deleteItem(group_id);
    }
}

void Scene::deleteGroup(int group_id) {
    if (group_object.hasItem(group_id)) {
        auto group = group_object.getItem(group_id);
        for (auto &child : group->children()) {
            auto obj = dynamic_cast<Geometry::Object *>(child);
            assert(obj != nullptr);
            ObjectId obj_id = obj_name_to_index[obj->name()];
            removeObjectById(obj_id);
        }
        group_name_to_index.erase(group->name());
        group_object.deleteItem(group_id);
        Utils::print("delete group id={}\n", group_id);
    }
}

std::pair<Utils::Framef, bool> Scene::getObjectGroupFrame(int group_id) {
    auto group = group_object.getItem(group_id);
    if (!group)
        VLogging.getLogger("scene").VWarning("{} is not a group object", group->name());
    switch (group->coordMode()) {
    case Utils::WorldCoordinate:
        return {group->worldFrame(), true};
    case Utils::CameraCoordinate:
        return {Utils::Framef(active_camera->position(), active_camera->u(), active_camera->v(),
                              active_camera->direction()),
                true};
    case Utils::ParentCoordinate:
        return {group->parentFrame(), true};
    case Utils::LocalCoordinate:
        return {group->localFrame(), false};
    default:
        break;
    }
    return {group->worldFrame(), true};
}

std::pair<Utils::Framef, bool> Scene::getObjectFrame(int obj_id) {
    auto obj = singleton_object.getItem(obj_id);
    switch (obj->coordMode()) {
    case Utils::WorldCoordinate:
        return {obj->worldFrame(), true};
    case Utils::CameraCoordinate:
        return {Utils::Framef(active_camera->position(), active_camera->u(), active_camera->v(),
                              active_camera->direction()),
                true};
    case Utils::ParentCoordinate:
        return {obj->parentFrame(), true};
    case Utils::LocalCoordinate:
        return {obj->localFrame(), false};
    default:
        break;
    }
    return {obj->worldFrame(), true};
}

int Scene::loadObject(const std::string &objPath, objectType type) {
    std::ifstream file(objPath);
    if (!file.is_open()) {
        VLogging.getLogger("Scene").VWarning("object file {} open failed", objPath);
        return -1;
    }
    file.close();
    if (type == POLY_MESH) {
        std::shared_ptr<Geometry::PolygonMesh> obj = std::make_shared<Geometry::PolygonMesh>(objPath);
        addObject(std::make_shared<Geometry::Object>(obj));
    } else if (type == POINTS_CLOUD) {
        std::shared_ptr<Geometry::PolygonMesh> obj = std::make_shared<Geometry::PolygonMesh>();
        obj->reconstructMesh(objPath);
        addObject(std::make_shared<Geometry::Object>(obj));
    }
    return 0;
}

void tetrahedronTest(std::unique_ptr<Geometry::Delaunay::Delaunay3D> &tetra) {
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
    tetra = std::make_unique<Geometry::Delaunay::Delaunay3D>();
    // PolygonMesh *poly = new PolygonMesh(vernon_base_dir + "models/Bunny_head.obj");
    // PolygonMesh *poly = new PolygonMesh(vernon_base_dir + "models/bunny.obj");
    Geometry::PolygonMesh *poly = new Geometry::PolygonMesh(vernon_base_dir + "models/Nefertiti_face.obj");
    *tetra << *poly;
}

void terrainTest(std::unique_ptr<Terrain> &terrain, Scene *scene) {
    terrain = std::make_unique<Terrain>(300, 300, 20);
    terrain->generate();
    terrain->addToScene(scene);
}

void Scene::initScene() {
    // Render::registerRenderPasses();
    // robot sim
    // robot = std::make_unique<Robotics::Robot>(vernon_base_dir + "robotics/models/cartpole.urdf");
    // robot = std::make_unique<Robotics::Robot>(vernon_base_dir + "robotics/models/littledog/LittleDog.urdf");
    // robot = std::make_unique<Robotics::Robot>(vernon_base_dir + "robotics/models/double_pendulum.urdf");
    // robot = std::make_unique<Robotics::Robot>(vernon_base_dir + "robotics/models/compass_gait_limit_cycle.urdf");
    // test tetrahedron
    // tetrahedronTest(tetra);
    // terrain generating
    // terrainTest(terrain, this);
}

LightId Scene::addLight(const std::shared_ptr<Light> &light) {
    LightId id = lights.addItem(light);
    if (!light->name().size()) {
        light->name() = Utils::format("Light {}", id);
    }
    light_name_to_id[light->name()] = id;
    return id;
}

void Scene::removeLightById(LightId id) { lights.deleteItem(id); }

void Scene::removeLightByName(const std::string &name) { removeLightById(light_name_to_id[name]); }

CameraId Scene::addCamera(const std::shared_ptr<Camera> &camera) {
    CameraId id = cameras.addItem(camera);
    if (!camera->name().size()) {
        camera->name() = Utils::format("Camera {}", id);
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

void Scene::setRenderMode(int mode) {
    renderMode = mode;
    // cout<<renderMode<<endl;
}

void Scene::genLOD(int level) {
    for (auto &obj : singleton_object) {
        for (auto &child : obj->children()) {
            auto mesh = dynamic_cast<Geometry::PolygonMesh *>(child);
            if (mesh)
                mesh->generateLOD(level);
        }
    }
}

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
    // render_graph.render(this);
    if (terrain)
        terrain->render();
    if (tetra) {
        std::cout << "render tetra" << std::endl;
        tetra->render(active_camera.get());
    }
    if (robot)
        robot->render(this);
    _framebuffer.unbind();
    // World::currentWorld()->manager()->getComponent<PhysicsEngine::Kinematics::Skeleton>(robot_entity).render(this);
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
    Utils::dumpPixelToFile("runtime_frames/screen" + std::to_string(render_num) + ".jpg", width, height, pixels);
}

void Scene::animationPlay(float ts) {
    if (animation)
        animation->update(ts);
    // motion.update();
}

void Scene::initMotion(float fps) {
    // motion.setFrame(fps);
    // for (auto &obj : objects) {
    //     motion.addObject(obj.second);
    // }
}

void Scene::resetMotion() {
    // motion.reset();
}

void Scene::updateMotion() {
    // motion.update();
}

void Scene::faceCulling(const Geometry::ViewField &region) {
    // Utils::println("near plane={}", region.near_plane);
    // Utils::println("far plane={}", region.far_plane);
    // Utils::println("left plane={}", region.left_plane);
    // Utils::println("right plane={}", region.right_plane);
    // Utils::println("top plane={}", region.top_plane);
    // Utils::println("bottom plane={}", region.bottom_plane);
    Geometry::ViewField rg = region;
    Geometry::SurfaceObjectRelation relations;
    std::function<bool(Geometry::SurfaceRelationType)> filter = [](Geometry::SurfaceRelationType rel) {
        if (rel == Geometry::BELOW || rel == Geometry::INTERSECT)
            return true;
        return false;
    };
    bvh.regionSelect(rg, relations, filter);
    // Utils::println("object size={}", relations.obj_name.size());
    // int face_size = relations.face_id.size();
    // for (int i = 0; i < face_size; ++i) {
    //     culling_faces[relations.names[i]].insert(relations.face_id[i]);
    //     VLogging.getLogger("ModelEditor").VDebug("selected face id={}", relations.face_id[i]);
    // }
}

Scene::~Scene() {}

} // namespace Vernon
