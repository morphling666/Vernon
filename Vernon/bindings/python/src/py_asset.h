#ifndef VERNON_PY_ASSET_H
#define VERNON_PY_ASSET_H

#include "utils/types.h"

#include <Eigen/Core>
#include <nanobind/nanobind.h>

#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vernon {

using RowMatrixX3f = Eigen::Matrix<f32, Eigen::Dynamic, 3, Eigen::RowMajor>;
using RowMatrixX2f = Eigen::Matrix<f32, Eigen::Dynamic, 2, Eigen::RowMajor>;
using RowMatrixX4f = Eigen::Matrix<f32, Eigen::Dynamic, 4, Eigen::RowMajor>;
using RowMatrixX4i = Eigen::Matrix<i32, Eigen::Dynamic, 4, Eigen::RowMajor>;

struct PyImportedTexture {
    std::string file_path;
    std::vector<u8> encoded_bytes;
    std::string content{"color"};
    bool flip_y{false};
};

struct PyImportedMaterial {
    std::string name;
    Eigen::Vector4f base_color{1.0F, 1.0F, 1.0F, 1.0F};
    Eigen::Vector3f emissive{0.0F, 0.0F, 0.0F};
    f32 metallic{0.0F};
    f32 roughness{0.5F};
    f32 normal_scale{1.0F};
    f32 occlusion_strength{1.0F};
    std::string blend{"opaque"};
    f32 alpha_cutoff{0.5F};
    std::optional<PyImportedTexture> base_color_map;
    std::optional<PyImportedTexture> metallic_roughness_map;
    std::optional<PyImportedTexture> normal_map;
    std::optional<PyImportedTexture> occlusion_map;
    std::optional<PyImportedTexture> emissive_map;
};

struct PyImportedMesh {
    std::string name;
    RowMatrixX3f points;
    std::vector<u32> corner_points;
    std::vector<u32> face_sizes;
    std::vector<u32> face_slots;
    std::vector<std::string> slot_names;
    std::optional<RowMatrixX3f> corner_normals;
    std::optional<RowMatrixX2f> corner_uvs;
    std::optional<RowMatrixX4f> corner_colors;
    std::optional<RowMatrixX4i> joints;
    std::optional<RowMatrixX4f> weights;
};

struct PyImportedRenderer {
    std::string name;
    usize mesh{0};
    std::vector<std::pair<u32, usize>> materials;
    std::optional<usize> skin;
};

struct PyImportedNode {
    std::string name;
    std::optional<usize> parent;
    Eigen::Vector3d translation{0.0, 0.0, 0.0};
    Eigen::Vector4d rotation{0.0, 0.0, 0.0, 1.0}; // x, y, z, w
    Eigen::Vector3d scale{1.0, 1.0, 1.0};
    std::vector<PyImportedRenderer> renderers;
};

struct PyImportedScene {
    std::vector<PyImportedMesh> meshes;
    std::vector<PyImportedMaterial> materials;
    std::vector<PyImportedNode> nodes;
};

// Compiles an authored texture manifest of any dimension in memory and returns its asset id; the build-time texture
// cook produces the artifacts.
std::string validateTextureAsset(const std::string &manifest_path, const std::string &asset_root);

// Imports a model file C++ reads (.gltf, .glb, .obj) as the Layer 2 assets of `asset_id` into the new folder `folder`
// (`importScene`, assets/design.md "Import"), `replace` deleting an existing one. `material_roots` serve the built-in
// lit materials. Returns the written files relative to `folder`.
std::vector<std::string> importModelFile(const std::string &source, const std::string &asset_id,
                                         const std::string &folder, const std::vector<std::string> &material_roots,
                                         bool replace);

// `importModelFile` for an ImportedScene Python built from `source` with `importer` (such as "assimp"), for formats C++
// does not read.
std::vector<std::string> importImportedScene(const std::string &asset_id, const PyImportedScene &py_scene,
                                             const std::string &folder, const std::vector<std::string> &material_roots,
                                             const std::string &source, const std::string &importer, bool replace);

// Returns all external mesh/texture/include files referenced by a URDF (`.urdf`), MJCF (`.xml`), or `*.robot.json`
// manifest so Python can pre-parse non-native meshes (`.stl`, `.dae`, `.ply`, `.fbx`, etc.) into `ImportedScene`.
std::vector<std::string> robotReferencedFiles(const std::string &source_path);

// Imports a URDF (`.urdf`), MJCF (`.xml`), or `*.robot.json` robot description as the Layer 2 assets of `asset_id`
// into the new folder `folder` (`robotics::importRobot`); an empty `asset_id` takes a manifest's. A mesh path in
// `mesh_scenes` is supplied from Python `ImportedScene` (formats C++ does not read); the rest use C++ `importFile`.
// Returns the written files relative to `folder`.
std::vector<std::string> importRobotAsset(const std::string &source_path, const std::string &asset_id,
                                          const std::string &folder, const std::vector<std::string> &material_roots,
                                          const std::unordered_map<std::string, PyImportedScene> &mesh_scenes,
                                          const std::string &base, bool collision_from_visuals, bool replace);

// Cooks every Layer 2 document under `source_roots` into `output_root` as the build's `VernonModelCooker` does
// (`cookAssets` with `assetCookKinds`), `material_roots` serving the built-in lit materials. Returns the warnings.
std::vector<std::string> cookAssetRoots(const std::vector<std::string> &source_roots, const std::string &output_root,
                                        const std::vector<std::string> &material_roots);

// Loads `<asset_id>.cooked.vprefab` (and every referenced MeshAsset, SkeletonAsset, BodyAsset, ColliderAsset, and
// MotorAsset) through C++ AssetService to verify editor/runtime loadability; returns the prefab's node count.
usize verifyCookedPrefab(const std::string &asset_id, const std::vector<std::string> &mount_roots);

// Mounts a directory of cooked assets onto the active process-wide AssetService.
void mountAssetRoot(const std::string &asset_root);

void bindAssets(nanobind::module_ &m);

} // namespace vernon

#endif
