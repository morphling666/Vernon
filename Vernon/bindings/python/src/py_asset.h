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

// Parses an authored model manifest and imports its source through VernonModel, returning its asset id.
std::string validateModelAsset(const std::string &manifest_path);

// Directly cooks an ImportedScene built in Python through VernonModel's CookWriter into `<asset_id>.cooked.vprefab` and
// its part artifacts (`.cooked.vmesh`, `.material_instance.json`, `.cooked.vtex`, `<asset_id>.model.cooked.json`) with
// no intermediate file format hop. Returns paths of written files relative to `output_root`.
std::vector<std::string> cookImportedScene(const std::string &asset_id, const PyImportedScene &py_scene,
                                           const std::string &output_root,
                                           const std::vector<std::string> &material_roots, u64 content_hash);

// Returns all external mesh/texture/include files referenced by a URDF (`.urdf`), MJCF (`.xml`), or `*.robot.json`
// manifest so Python can pre-parse non-native meshes (`.stl`, `.dae`, `.ply`, `.fbx`, etc.) into `ImportedScene`.
std::vector<std::string> robotReferencedFiles(const std::string &source_path);

// Directly cooks a URDF (`.urdf`), MJCF (`.xml`), or `*.robot.json` robot description through C++ `splitRobot` and
// `CookWriter` into `<asset_id>.cooked.vprefab` + skeleton, bodies, colliders, meshes, materials, physics materials,
// motors, and `<asset_id>.robot.cooked.json`. Any mesh path present in `mesh_scenes` is supplied from Python
// `ImportedScene` (avoiding C++ Assimp); all remaining native meshes (`.gltf`, `.glb`, `.obj`) use C++ `importFile`.
std::vector<std::string> cookRobotAsset(const std::string &source_path, const std::string &asset_id,
                                        const std::string &output_root, const std::vector<std::string> &material_roots,
                                        const std::unordered_map<std::string, PyImportedScene> &mesh_scenes,
                                        const std::string &base, bool collision_from_visuals, u64 content_hash);

// Loads `<asset_id>.cooked.vprefab` (and every referenced MeshAsset, SkeletonAsset, BodyAsset, ColliderAsset, and
// MotorAsset) through C++ AssetService to verify editor/runtime loadability; returns the prefab's node count.
usize verifyCookedPrefab(const std::string &asset_id, const std::vector<std::string> &mount_roots);

// Mounts a directory of cooked assets onto the active process-wide AssetService.
void mountAssetRoot(const std::string &asset_root);

void bindAssets(nanobind::module_ &m);

} // namespace vernon

#endif
