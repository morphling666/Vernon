#include "py_asset.h"

#include "asset/asset_service.h"
#include "model/asset_cook.h"
#include "model/import/imported_mesh.h"
#include "model/import/imported_scene.h"
#include "model/import/importer.h"
#include "model/model_asset_providers.h"
#include "model/model_cook.h"
#include "model/model_import.h"
#include "physics/physics_assets.h"
#include "render/material/asset/material_provider.h"
#include "render/texture/asset/texture_compiler.h"
#include "render/texture/asset/texture_cook.h"
#include "robotics/robot_assets.h"
#include "utils/file_io.h"
#include "utils/fnv_hash.h"

#include <Eigen/Geometry>
#include <nanobind/eigen/dense.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/vector.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace nb = nanobind;

namespace vernon {
namespace {

render::TextureContent parseTextureContent(const std::string &name) {
    if (name == "color") {
        return render::TextureContent::Color;
    }
    if (name == "linear") {
        return render::TextureContent::Linear;
    }
    if (name == "normal") {
        return render::TextureContent::Normal;
    }
    if (name == "data") {
        return render::TextureContent::Data;
    }
    if (name == "hdr") {
        return render::TextureContent::HDR;
    }
    throw std::runtime_error("Unsupported texture content '" + name + "'");
}

render::material::MaterialBlend parseMaterialBlend(const std::string &name) {
    if (name == "opaque") {
        return render::material::MaterialBlend::Opaque;
    }
    if (name == "masked") {
        return render::material::MaterialBlend::Masked;
    }
    if (name == "translucent") {
        return render::material::MaterialBlend::Translucent;
    }
    throw std::runtime_error("Unsupported material blend '" + name + "'");
}

ImportedTexture convertTexture(const PyImportedTexture &src) {
    ImportedTexture out;
    out.options.content = parseTextureContent(src.content);
    out.options.flip_y = src.flip_y;
    if (!src.file_path.empty()) {
        out.source = std::filesystem::path(src.file_path);
    } else if (!src.encoded_bytes.empty()) {
        out.source = std::make_shared<const std::vector<u8>>(src.encoded_bytes);
    } else {
        throw std::runtime_error("ImportedTexture requires either file_path or encoded_bytes");
    }
    return out;
}

ImportedScene buildImportedScene(const PyImportedScene &py_scene) {
    ImportedScene scene;

    scene.meshes.reserve(py_scene.meshes.size());
    for (usize mi = 0; mi < py_scene.meshes.size(); ++mi) {
        const PyImportedMesh &src = py_scene.meshes[mi];
        const std::string label = src.name.empty() ? ("mesh_" + std::to_string(mi)) : src.name;
        const usize num_points = static_cast<usize>(src.points.rows());
        const usize num_corners = src.corner_points.size();

        ImportedMesh mesh;
        mesh.points.reserve(num_points);
        for (usize p = 0; p < num_points; ++p) {
            mesh.points.emplace_back(src.points(static_cast<Eigen::Index>(p), 0),
                                     src.points(static_cast<Eigen::Index>(p), 1),
                                     src.points(static_cast<Eigen::Index>(p), 2));
        }

        if (src.joints.has_value() != src.weights.has_value()) {
            throw std::runtime_error("Mesh '" + label + "': joints and weights must both be set or both omitted");
        }
        if (src.joints.has_value()) {
            if (static_cast<usize>(src.joints->rows()) != num_points ||
                static_cast<usize>(src.weights->rows()) != num_points) {
                throw std::runtime_error("Mesh '" + label + "': joints/weights row count must match points");
            }
            mesh.joints.reserve(num_points);
            mesh.weights.reserve(num_points);
            for (usize p = 0; p < num_points; ++p) {
                const auto row = static_cast<Eigen::Index>(p);
                mesh.joints.emplace_back((*src.joints)(row, 0), (*src.joints)(row, 1), (*src.joints)(row, 2),
                                         (*src.joints)(row, 3));
                mesh.weights.emplace_back((*src.weights)(row, 0), (*src.weights)(row, 1), (*src.weights)(row, 2),
                                          (*src.weights)(row, 3));
            }
        }

        if (src.corner_normals.has_value() && static_cast<usize>(src.corner_normals->rows()) != num_corners) {
            throw std::runtime_error("Mesh '" + label + "': corner_normals row count must match corner_points");
        }
        if (src.corner_uvs.has_value() && static_cast<usize>(src.corner_uvs->rows()) != num_corners) {
            throw std::runtime_error("Mesh '" + label + "': corner_uvs row count must match corner_points");
        }
        if (src.corner_colors.has_value() && static_cast<usize>(src.corner_colors->rows()) != num_corners) {
            throw std::runtime_error("Mesh '" + label + "': corner_colors row count must match corner_points");
        }

        const usize num_faces = src.face_sizes.size();
        if (!src.face_slots.empty() && src.face_slots.size() != num_faces) {
            throw std::runtime_error("Mesh '" + label + "': face_slots length must match face_sizes");
        }

        usize cursor = 0;
        for (usize f = 0; f < num_faces; ++f) {
            const u32 sz = src.face_sizes[f];
            if (cursor + sz > num_corners) {
                throw std::runtime_error("Mesh '" + label + "': face_sizes exceed corner_points length");
            }
            std::vector<ImportedMesh::Corner> face;
            face.reserve(sz);
            for (u32 k = 0; k < sz; ++k) {
                const usize c = cursor + k;
                const auto crow = static_cast<Eigen::Index>(c);
                ImportedMesh::Corner corner{src.corner_points[c], none, none, none};
                if (src.corner_normals.has_value()) {
                    corner.normal = Eigen::Vector3f((*src.corner_normals)(crow, 0), (*src.corner_normals)(crow, 1),
                                                    (*src.corner_normals)(crow, 2));
                }
                if (src.corner_uvs.has_value()) {
                    corner.uv = Eigen::Vector2f((*src.corner_uvs)(crow, 0), (*src.corner_uvs)(crow, 1));
                }
                if (src.corner_colors.has_value()) {
                    corner.color = Eigen::Vector4f((*src.corner_colors)(crow, 0), (*src.corner_colors)(crow, 1),
                                                   (*src.corner_colors)(crow, 2), (*src.corner_colors)(crow, 3));
                }
                face.push_back(corner);
            }
            cursor += sz;
            const u32 slot = src.face_slots.empty() ? 0U : src.face_slots[f];
            mesh.addFace(std::move(face), slot);
        }
        if (cursor != num_corners) {
            throw std::runtime_error("Mesh '" + label + "': corner_points has trailing unused corners");
        }
        if (!src.slot_names.empty()) {
            mesh.slot_names = src.slot_names;
        } else if (mesh.slot_names.empty()) {
            mesh.slot_names.emplace_back("default");
        }

        auto description = describeImportedMesh(mesh, label);
        if (!description) {
            throw std::runtime_error(description.unwrap_err());
        }
        scene.meshes.push_back(ImportedGeometry{label, std::move(description).unwrap()});
    }

    scene.materials.reserve(py_scene.materials.size());
    for (const PyImportedMaterial &src : py_scene.materials) {
        ImportedMaterial mat;
        mat.name = src.name;
        mat.desc.base_color = src.base_color;
        mat.desc.emissive = src.emissive;
        mat.desc.metallic = src.metallic;
        mat.desc.roughness = src.roughness;
        mat.desc.normal_scale = src.normal_scale;
        mat.desc.occlusion_strength = src.occlusion_strength;
        mat.desc.blend = parseMaterialBlend(src.blend);
        mat.desc.alpha_cutoff = src.alpha_cutoff;
        if (src.base_color_map.has_value()) {
            mat.maps.base_color = convertTexture(*src.base_color_map);
        }
        if (src.metallic_roughness_map.has_value()) {
            mat.maps.metallic_roughness = convertTexture(*src.metallic_roughness_map);
        }
        if (src.normal_map.has_value()) {
            mat.maps.normal = convertTexture(*src.normal_map);
        }
        if (src.occlusion_map.has_value()) {
            mat.maps.occlusion = convertTexture(*src.occlusion_map);
        }
        if (src.emissive_map.has_value()) {
            mat.maps.emissive = convertTexture(*src.emissive_map);
        }
        scene.materials.push_back(std::move(mat));
    }

    scene.nodes.reserve(py_scene.nodes.size());
    for (const PyImportedNode &src : py_scene.nodes) {
        ImportedNode node;
        node.name = src.name;
        if (src.parent.has_value()) {
            node.parent = *src.parent;
        }
        Eigen::Quaterniond q(src.rotation.w(), src.rotation.x(), src.rotation.y(), src.rotation.z());
        if (q.squaredNorm() <= 0.0) {
            q = Eigen::Quaterniond::Identity();
        } else {
            q.normalize();
        }
        auto rotation = utils::Rotation<f64, 3>::nearest(q.toRotationMatrix());
        if (!rotation) {
            throw std::runtime_error("Node '" + src.name + "' has invalid rotation");
        }
        auto transform =
            utils::VectorScaleTransform<f64, 3>::from(std::move(rotation).unwrap(), src.scale, src.translation);
        if (!transform) {
            throw std::runtime_error("Node '" + src.name + "' has zero or non-finite scale");
        }
        node.parent_from_local = std::move(transform).unwrap();

        for (const PyImportedRenderer &rsrc : src.renderers) {
            ImportedRenderer renderer;
            renderer.name = rsrc.name;
            renderer.mesh = rsrc.mesh;
            for (const auto &[slot, mat_idx] : rsrc.materials) {
                renderer.materials[slot] = mat_idx;
            }
            if (rsrc.skin.has_value()) {
                renderer.skin = *rsrc.skin;
            }
            node.renderers.push_back(std::move(renderer));
        }
        scene.nodes.push_back(std::move(node));
    }

    if (auto valid = scene.validate(); !valid) {
        throw std::runtime_error(valid.unwrap_err());
    }
    return scene;
}

class ScopedAssetService {
public:
    explicit ScopedAssetService(const std::vector<std::string> &mounts) {
        if (asset::AssetService::initialized()) {
            return;
        }
        asset::AssetServiceConfig config;
        for (auto providers : {render::material::addMaterialAssetProviders(config), addSceneAssetProviders(config),
                               physics::addPhysicsAssetProviders(config)}) {
            if (!providers) {
                throw std::runtime_error("Failed to register asset providers: " + providers.unwrap_err());
            }
        }
        for (const std::string &root : mounts) {
            config.mounts.emplace_back(root);
        }
        if (auto initialized = asset::AssetService::init(std::move(config)); !initialized) {
            throw std::runtime_error("Failed to initialize AssetService: " + initialized.unwrap_err());
        }
        owned_ = true;
    }

    ~ScopedAssetService() {
        if (owned_) {
            asset::AssetService::destroy();
        }
    }

private:
    bool owned_{false};
};

std::string canonicalPathKey(const std::filesystem::path &path) {
    std::error_code ec;
    const auto canonical = std::filesystem::weakly_canonical(path, ec);
    return (ec ? path.lexically_normal() : canonical).generic_string();
}

bool isRobotManifestPath(const std::filesystem::path &path) {
    const std::string filename = path.filename().string();
    const std::string_view suffix = robotics::robot_manifest_suffix;
    return filename.size() >= suffix.size() &&
           std::string_view(filename).substr(filename.size() - suffix.size()) == suffix;
}

} // namespace

std::string validateTextureAsset(const std::string &manifest_path, const std::string &asset_root) {
    auto descriptor = render::parseTextureManifest(manifest_path, asset_root);
    if (!descriptor) {
        throw std::runtime_error(descriptor.unwrap_err());
    }
    auto data = render::TextureCompiler{}.compile(descriptor.unwrap());
    if (!data) {
        throw std::runtime_error(data.unwrap_err());
    }
    return descriptor.unwrap().id;
}

namespace {

/// The scene as the Layer 2 assets of `asset_id` in `folder`, with `source` hashed into its provenance.
std::vector<std::string> importIntoFolder(const ImportedScene &scene, const std::string &asset_id,
                                          const std::string &folder, const std::vector<std::string> &material_roots,
                                          const std::string &source, const std::string &importer, bool replace) {
    const asset::AssetId id(asset_id);
    if (auto valid = id.validate(); !valid) {
        throw std::runtime_error(valid.unwrap_err());
    }
    if (material_roots.empty()) {
        throw std::runtime_error("an import requires at least one material_root serving the built-in lit materials");
    }
    auto bytes = utils::readFile(source);
    if (!bytes) {
        throw std::runtime_error(bytes.unwrap_err());
    }
    u64 hash = utils::fnv_offset;
    utils::fnvBytes(hash, bytes.unwrap().data(), bytes.unwrap().size());
    ScopedAssetService scoped_service(material_roots);
    const ImportProvenance provenance{std::filesystem::path(source).filename().string(), hash, importer, {}};
    auto files = importScene(scene, id, folder, provenance, replace);
    if (!files) {
        throw std::runtime_error(files.unwrap_err());
    }
    std::vector<std::string> relative;
    for (const std::filesystem::path &file : files.unwrap().files) {
        relative.push_back(file.generic_string());
    }
    return relative;
}

} // namespace

std::vector<std::string> importModelFile(const std::string &source, const std::string &asset_id,
                                         const std::string &folder, const std::vector<std::string> &material_roots,
                                         bool replace) {
    auto scene = importFile(source);
    if (!scene) {
        throw std::runtime_error(scene.unwrap_err());
    }
    std::string importer = std::filesystem::path(source).extension().string();
    std::transform(importer.begin(), importer.end(), importer.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return importIntoFolder(scene.unwrap(), asset_id, folder, material_roots, source,
                            importer == ".obj" ? "obj" : "gltf", replace);
}

std::vector<std::string> importImportedScene(const std::string &asset_id, const PyImportedScene &py_scene,
                                             const std::string &folder, const std::vector<std::string> &material_roots,
                                             const std::string &source, const std::string &importer, bool replace) {
    return importIntoFolder(buildImportedScene(py_scene), asset_id, folder, material_roots, source, importer, replace);
}

std::vector<std::string> robotReferencedFiles(const std::string &source_path) {
    std::filesystem::path robot_path(source_path);
    if (isRobotManifestPath(robot_path)) {
        auto manifest = robotics::RobotManifest::parse(robot_path);
        if (!manifest) {
            throw std::runtime_error(manifest.unwrap_err());
        }
        robot_path = manifest.unwrap().source;
    }
    auto description = robotics::readRobot(robot_path);
    if (!description) {
        throw std::runtime_error(description.unwrap_err());
    }
    std::vector<std::string> files;
    for (const std::filesystem::path &file : robotics::robotFiles(description.unwrap())) {
        files.push_back(canonicalPathKey(file));
    }
    return files;
}

std::vector<std::string> importRobotAsset(const std::string &source_path, const std::string &asset_id,
                                          const std::string &folder, const std::vector<std::string> &material_roots,
                                          const std::unordered_map<std::string, PyImportedScene> &mesh_scenes,
                                          const std::string &base, bool collision_from_visuals, bool replace) {
    if (material_roots.empty()) {
        throw std::runtime_error("an import requires at least one material_root serving the built-in lit materials");
    }
    std::filesystem::path robot_path(source_path);
    robotics::RobotOptions options;
    std::vector<robotics::ActuatorGroup> actuators;
    std::string resolved_id = asset_id;
    nlohmann::json recorded = nlohmann::json::object();
    if (isRobotManifestPath(robot_path)) {
        auto manifest = robotics::RobotManifest::parse(robot_path);
        if (!manifest) {
            throw std::runtime_error(manifest.unwrap_err());
        }
        robot_path = manifest.unwrap().source;
        options = manifest.unwrap().options;
        actuators = std::move(manifest.unwrap().actuators);
        if (resolved_id.empty()) {
            resolved_id = manifest.unwrap().id.string();
        }
        recorded["manifest"] = std::filesystem::path(source_path).filename().string();
    }
    if (base == "fixed") {
        options.base = JointType::Fixed;
    } else if (base == "free") {
        options.base = JointType::Free;
    } else if (!base.empty()) {
        throw std::runtime_error("robot base must be 'free', 'fixed', or empty");
    }
    options.collision_from_visuals = options.collision_from_visuals || collision_from_visuals;
    if (options.base) {
        recorded["base"] = *options.base == JointType::Fixed ? "fixed" : "free";
    }
    if (options.collision_from_visuals) {
        recorded["collision_from_visuals"] = true;
    }
    const asset::AssetId id(resolved_id);
    if (auto valid = id.validate(); !valid) {
        throw std::runtime_error(valid.unwrap_err());
    }
    auto description = robotics::readRobot(robot_path);
    if (!description) {
        throw std::runtime_error(description.unwrap_err());
    }
    std::unordered_map<std::string, const PyImportedScene *> scene_lookup;
    for (const auto &[key, py_scene] : mesh_scenes) {
        scene_lookup.emplace(canonicalPathKey(std::filesystem::path(key)), &py_scene);
    }
    const auto import = [&](const std::filesystem::path &mesh_path) -> Result<ImportedScene, std::string> {
        const auto found = scene_lookup.find(canonicalPathKey(mesh_path));
        if (found != scene_lookup.end()) {
            try {
                return Ok(buildImportedScene(*found->second));
            } catch (const std::exception &error) {
                return Err(mesh_path.string() + ": " + error.what());
            }
        }
        return importFile(mesh_path);
    };
    u64 hash = utils::fnv_offset;
    if (!utils::fnvFile(hash, robot_path)) {
        throw std::runtime_error("cannot read " + robot_path.string());
    }
    std::string importer = robot_path.extension().string();
    std::transform(importer.begin(), importer.end(), importer.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    const ImportProvenance provenance{robot_path.filename().string(), hash, importer == ".xml" ? "mjcf" : "urdf",
                                      std::move(recorded)};
    ScopedAssetService scoped_service(material_roots);
    auto imported =
        robotics::importRobot(description.unwrap(), id, folder, options, actuators, import, provenance, replace);
    if (!imported) {
        throw std::runtime_error(imported.unwrap_err());
    }
    std::vector<std::string> relative;
    for (const std::filesystem::path &file : imported.unwrap().files) {
        relative.push_back(file.generic_string());
    }
    return relative;
}

std::vector<std::string> cookAssetRoots(const std::vector<std::string> &source_roots, const std::string &output_root,
                                        const std::vector<std::string> &material_roots) {
    std::vector<std::filesystem::path> roots(source_roots.begin(), source_roots.end());
    ScopedAssetService scoped_service(material_roots);
    auto summary = cookAssets(roots, output_root, assetCookKinds());
    if (!summary) {
        throw std::runtime_error(summary.unwrap_err());
    }
    return summary.unwrap().warnings;
}

usize verifyCookedPrefab(const std::string &asset_id, const std::vector<std::string> &mount_roots) {
    const asset::AssetId id(asset_id);
    if (auto valid = id.validate(); !valid) {
        throw std::runtime_error(valid.unwrap_err());
    }
    ScopedAssetService scoped_service(mount_roots);
    auto prefab = asset::AssetService::load<PrefabAsset>(id);
    if (!prefab) {
        throw std::runtime_error("Failed to load cooked prefab '" + asset_id + "': " + prefab.unwrap_err());
    }
    for (const auto &node : prefab.unwrap()->nodes) {
        for (const auto &renderer : node.renderers) {
            auto mesh = asset::AssetService::load<MeshAsset>(renderer.mesh);
            if (!mesh) {
                throw std::runtime_error("Failed to load mesh '" + renderer.mesh.string() + "' referenced by prefab '" +
                                         asset_id + "': " + mesh.unwrap_err());
            }
        }
    }
    for (const auto &skeleton : prefab.unwrap()->skeletons) {
        auto loaded = asset::AssetService::load<SkeletonAsset>(skeleton.skeleton);
        if (!loaded) {
            throw std::runtime_error("Failed to load skeleton '" + skeleton.skeleton.string() +
                                     "' referenced by prefab '" + asset_id + "': " + loaded.unwrap_err());
        }
    }
    for (const auto &body : prefab.unwrap()->bodies) {
        if (body.body) {
            auto loaded = asset::AssetService::load<physics::BodyAsset>(*body.body);
            if (!loaded) {
                throw std::runtime_error("Failed to load body '" + body.body->string() + "' referenced by prefab '" +
                                         asset_id + "': " + loaded.unwrap_err());
            }
        }
    }
    for (const auto &collision : prefab.unwrap()->collisions) {
        auto loaded = asset::AssetService::load<physics::ColliderAsset>(collision.collider);
        if (!loaded) {
            throw std::runtime_error("Failed to load collider '" + collision.collider.string() +
                                     "' referenced by prefab '" + asset_id + "': " + loaded.unwrap_err());
        }
    }
    for (const auto &actuator : prefab.unwrap()->actuators) {
        auto loaded = asset::AssetService::load<physics::MotorAsset>(actuator.motor);
        if (!loaded) {
            throw std::runtime_error("Failed to load motor '" + actuator.motor.string() + "' referenced by prefab '" +
                                     asset_id + "': " + loaded.unwrap_err());
        }
    }
    return prefab.unwrap()->nodes.size();
}

void mountAssetRoot(const std::string &asset_root) {
    if (auto mounted = asset::AssetService::mount(asset_root); !mounted) {
        throw std::runtime_error(mounted.unwrap_err());
    }
}

void bindAssets(nb::module_ &m) {
    m.def("validate_texture_asset", &validateTextureAsset, nb::arg("manifest_path"), nb::arg("asset_root"),
          nb::call_guard<nb::gil_scoped_release>());

    nb::class_<PyImportedTexture>(m, "ImportedTexture")
        .def(nb::init<>())
        .def_rw("file_path", &PyImportedTexture::file_path)
        .def_rw("encoded_bytes", &PyImportedTexture::encoded_bytes)
        .def_rw("content", &PyImportedTexture::content)
        .def_rw("flip_y", &PyImportedTexture::flip_y);

    nb::class_<PyImportedMaterial>(m, "ImportedMaterial")
        .def(nb::init<>())
        .def_rw("name", &PyImportedMaterial::name)
        .def_rw("base_color", &PyImportedMaterial::base_color)
        .def_rw("emissive", &PyImportedMaterial::emissive)
        .def_rw("metallic", &PyImportedMaterial::metallic)
        .def_rw("roughness", &PyImportedMaterial::roughness)
        .def_rw("normal_scale", &PyImportedMaterial::normal_scale)
        .def_rw("occlusion_strength", &PyImportedMaterial::occlusion_strength)
        .def_rw("blend", &PyImportedMaterial::blend)
        .def_rw("alpha_cutoff", &PyImportedMaterial::alpha_cutoff)
        .def_rw("base_color_map", &PyImportedMaterial::base_color_map)
        .def_rw("metallic_roughness_map", &PyImportedMaterial::metallic_roughness_map)
        .def_rw("normal_map", &PyImportedMaterial::normal_map)
        .def_rw("occlusion_map", &PyImportedMaterial::occlusion_map)
        .def_rw("emissive_map", &PyImportedMaterial::emissive_map);

    nb::class_<PyImportedMesh>(m, "ImportedMesh")
        .def(nb::init<>())
        .def_rw("name", &PyImportedMesh::name)
        .def_rw("points", &PyImportedMesh::points)
        .def_rw("corner_points", &PyImportedMesh::corner_points)
        .def_rw("face_sizes", &PyImportedMesh::face_sizes)
        .def_rw("face_slots", &PyImportedMesh::face_slots)
        .def_rw("slot_names", &PyImportedMesh::slot_names)
        .def_rw("corner_normals", &PyImportedMesh::corner_normals)
        .def_rw("corner_uvs", &PyImportedMesh::corner_uvs)
        .def_rw("corner_colors", &PyImportedMesh::corner_colors)
        .def_rw("joints", &PyImportedMesh::joints)
        .def_rw("weights", &PyImportedMesh::weights);

    nb::class_<PyImportedRenderer>(m, "ImportedRenderer")
        .def(nb::init<>())
        .def_rw("name", &PyImportedRenderer::name)
        .def_rw("mesh", &PyImportedRenderer::mesh)
        .def_rw("materials", &PyImportedRenderer::materials)
        .def_rw("skin", &PyImportedRenderer::skin);

    nb::class_<PyImportedNode>(m, "ImportedNode")
        .def(nb::init<>())
        .def_rw("name", &PyImportedNode::name)
        .def_rw("parent", &PyImportedNode::parent)
        .def_rw("translation", &PyImportedNode::translation)
        .def_rw("rotation", &PyImportedNode::rotation)
        .def_rw("scale", &PyImportedNode::scale)
        .def_rw("renderers", &PyImportedNode::renderers);

    nb::class_<PyImportedScene>(m, "ImportedScene")
        .def(nb::init<>())
        .def_rw("meshes", &PyImportedScene::meshes)
        .def_rw("materials", &PyImportedScene::materials)
        .def_rw("nodes", &PyImportedScene::nodes);

    m.def("import_model_file", &importModelFile, nb::arg("source"), nb::arg("asset_id"), nb::arg("folder"),
          nb::arg("material_roots"), nb::arg("replace") = false, nb::call_guard<nb::gil_scoped_release>());
    m.def("import_imported_scene", &importImportedScene, nb::arg("asset_id"), nb::arg("scene"), nb::arg("folder"),
          nb::arg("material_roots"), nb::arg("source"), nb::arg("importer"), nb::arg("replace") = false,
          nb::call_guard<nb::gil_scoped_release>());
    m.def("robot_referenced_files", &robotReferencedFiles, nb::arg("source_path"),
          nb::call_guard<nb::gil_scoped_release>());
    m.def("cook_asset_roots", &cookAssetRoots, nb::arg("source_roots"), nb::arg("output_root"),
          nb::arg("material_roots"), nb::call_guard<nb::gil_scoped_release>());
    m.def("import_robot", &importRobotAsset, nb::arg("source_path"), nb::arg("asset_id"), nb::arg("folder"),
          nb::arg("material_roots"), nb::arg("mesh_scenes") = std::unordered_map<std::string, PyImportedScene>{},
          nb::arg("base") = "", nb::arg("collision_from_visuals") = false, nb::arg("replace") = false,
          nb::call_guard<nb::gil_scoped_release>());
    m.def("verify_cooked_prefab", &verifyCookedPrefab, nb::arg("asset_id"), nb::arg("mount_roots"),
          nb::call_guard<nb::gil_scoped_release>());
    m.def("mount_asset_root", &mountAssetRoot, nb::arg("asset_root"), nb::call_guard<nb::gil_scoped_release>());
}

} // namespace vernon
