#include "model/import/gltf_import.h"
#include "geometry/algorithm/compute_normals.h"
#include "model/import/imported_mesh.h"
#include "model/mesh_build.h"
#include "utils/format.hpp"
#include "utils/log.h"
#include <algorithm>
#include <array>
#include <cstring>
#include <functional>
#include <numeric>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

using namespace std;
using namespace Eigen;

namespace vernon {
namespace {

const render::SamplerDescriptor2D &textureSampler(const GLTFData &data, int sampler_id) {
    static const render::SamplerDescriptor2D default_sampler;
    if (sampler_id < 0 || static_cast<usize>(sampler_id) >= data.gltfSampler.size()) {
        return default_sampler;
    }
    return data.gltfSampler[static_cast<usize>(sampler_id)].descriptor;
}

usize componentBytes(AccessorComponentType type) {
    switch (type) {
    case BYTE:
    case UNSIGNED_BYTE:
        return 1;
    case SHORT:
    case UNSIGNED_SHORT:
        return 2;
    case UNSIGNED_INT:
    case FLOAT:
        return 4;
    }
    return 0;
}

usize elementComponents(AccessorDataType type) {
    switch (type) {
    case SCALAR:
        return 1;
    case VEC2:
        return 2;
    case VEC3:
        return 3;
    case VEC4:
    case MAT2:
        return 4;
    case MAT3:
        return 9;
    case MAT4:
        return 16;
    }
    return 0;
}

template <typename T> T load(const u8 *bytes) {
    T value;
    std::memcpy(&value, bytes, sizeof(T));
    return value;
}

f64 readComponent(const u8 *bytes, AccessorComponentType type, bool normalized) {
    switch (type) {
    case BYTE:
        return normalized ? std::max(load<i8>(bytes) / 127.0, -1.0) : load<i8>(bytes);
    case UNSIGNED_BYTE:
        return normalized ? load<u8>(bytes) / 255.0 : load<u8>(bytes);
    case SHORT:
        return normalized ? std::max(load<i16>(bytes) / 32767.0, -1.0) : load<i16>(bytes);
    case UNSIGNED_SHORT:
        return normalized ? load<u16>(bytes) / 65535.0 : load<u16>(bytes);
    case UNSIGNED_INT:
        return load<u32>(bytes);
    case FLOAT:
        return load<f32>(bytes);
    }
    return 0.0;
}

/// The numbers of accessor `id`, `components` per element, element after element.
template <typename T> Result<std::vector<T>, std::string> readAccessor(const GLTFData &data, int id, usize components) {
    if (id < 0 || static_cast<usize>(id) >= data.gltfAccessor.size()) {
        return Err(utils::format("glTF accessor {} does not exist", id));
    }
    const GLTFAccessor &accessor = data.gltfAccessor[static_cast<usize>(id)];
    if (elementComponents(accessor.type) != components || accessor.count < 0) {
        return Err(utils::format("glTF accessor {} does not hold {} numbers per element", id, components));
    }
    const auto count = static_cast<usize>(accessor.count);
    std::vector<T> values(count * components, T{});
    if (accessor.bufferView < 0) {
        return Ok(std::move(values));
    }
    if (static_cast<usize>(accessor.bufferView) >= data.gltfBufferView.size() ||
        data.gltfBufferView[static_cast<usize>(accessor.bufferView)].buffer < 0 ||
        static_cast<usize>(data.gltfBufferView[static_cast<usize>(accessor.bufferView)].buffer) >=
            data.gltfBufferData.size()) {
        return Err(utils::format("glTF accessor {} names a missing buffer", id));
    }
    const GLTFBufferView &view = data.gltfBufferView[static_cast<usize>(accessor.bufferView)];
    const std::vector<u8> &buffer = data.gltfBufferData[static_cast<usize>(view.buffer)];
    const usize bytes = componentBytes(accessor.componentType);
    const usize stride = view.byteStride > 0 ? static_cast<usize>(view.byteStride) : bytes * components;
    const usize begin = view.byteOffset + accessor.byteOffset;
    if (count != 0 && begin + stride * (count - 1) + bytes * components > buffer.size()) {
        return Err(utils::format("glTF accessor {} runs past its buffer", id));
    }
    for (usize element = 0; element < count; ++element) {
        for (usize component = 0; component < components; ++component) {
            values[element * components + component] =
                static_cast<T>(readComponent(buffer.data() + begin + element * stride + component * bytes,
                                             accessor.componentType, accessor.normalized));
        }
    }
    return Ok(std::move(values));
}

/// The triangles a primitive draws, as vertex triples; points and lines give none.
Result<std::vector<std::array<u32, 3>>, std::string>
primitiveTriangles(const GLTFData &data, const GLTFPrimitive &primitive, usize vertices) {
    std::vector<u32> order;
    if (primitive.indices == -1) {
        order.resize(vertices);
        std::iota(order.begin(), order.end(), 0U);
    } else {
        auto indices = readAccessor<u32>(data, primitive.indices, 1);
        if (!indices) {
            return Err(std::move(indices).unwrap_err());
        }
        order = std::move(indices).unwrap();
    }
    if (std::any_of(order.begin(), order.end(), [vertices](u32 index) { return index >= vertices; })) {
        return Err(utils::format("glTF accessor {} indexes past the primitive's vertices", primitive.indices));
    }
    std::vector<std::array<u32, 3>> triangles;
    const usize size = order.size();
    if (primitive.mode == 4) {
        for (usize first = 0; first + 2 < size; first += 3) {
            triangles.push_back({order[first], order[first + 1], order[first + 2]});
        }
    } else if (primitive.mode == 5) {
        // Every other strip triangle swaps its last two vertices to keep the winding.
        for (usize first = 0; first + 2 < size; ++first) {
            const usize odd = first % 2;
            triangles.push_back({order[first], order[first + 1 + odd], order[first + 2 - odd]});
        }
    } else if (primitive.mode == 6) {
        for (usize first = 1; first + 1 < size; ++first) {
            triangles.push_back({order[first], order[first + 1], order[0]});
        }
    }
    return Ok(std::move(triangles));
}

} // namespace

Result<Option<ImportedTexture>, std::string> GLTFImporter::importTexture(int texture_id,
                                                                         render::TextureContent content) {
    if (texture_id == -1) {
        return Ok(Option<ImportedTexture>());
    }
    if (texture_id < 0 || static_cast<usize>(texture_id) >= data_.gltfTexture.size()) {
        return Err(utils::format("glTF texture {} does not exist", texture_id));
    }
    const GLTFTexture &texture = data_.gltfTexture[static_cast<usize>(texture_id)];
    if (texture.source < 0 || static_cast<usize>(texture.source) >= data_.gltfImage.size()) {
        return Err(utils::format("glTF texture {} references an invalid image", texture_id));
    }
    const GLTFImage &image = data_.gltfImage[static_cast<usize>(texture.source)];
    ImportedTexture imported;
    imported.options = {content, false};
    imported.sampler = textureSampler(data_, texture.sampler);
    if (image.bufferView != -1) {
        ImportedTexture::EncodedImage &encoded = images_[texture.source];
        if (!encoded) {
            if (static_cast<usize>(image.bufferView) >= data_.gltfBufferView.size()) {
                return Err(utils::format("glTF image {} names a missing buffer view", texture.source));
            }
            const GLTFBufferView &view = data_.gltfBufferView[static_cast<usize>(image.bufferView)];
            if (view.buffer < 0 || static_cast<usize>(view.buffer) >= data_.gltfBufferData.size() ||
                view.byteOffset + view.byteLength > data_.gltfBufferData[static_cast<usize>(view.buffer)].size()) {
                return Err(utils::format("glTF image {} runs past its buffer", texture.source));
            }
            const auto begin = data_.gltfBufferData[static_cast<usize>(view.buffer)].begin() +
                               static_cast<std::ptrdiff_t>(view.byteOffset);
            encoded =
                std::make_shared<const std::vector<u8>>(begin, begin + static_cast<std::ptrdiff_t>(view.byteLength));
        }
        imported.source = encoded;
    } else if (!image.uri.empty()) {
        imported.source = std::filesystem::path(image.uri);
    } else {
        return Err(utils::format("glTF image {} has no source", texture.source));
    }
    return Ok(Option<ImportedTexture>(std::move(imported)));
}

Result<usize, std::string> GLTFImporter::importMaterial(int material_id) {
    const auto cached = materials_.find(material_id);
    if (cached != materials_.end()) {
        return Ok(cached->second);
    }
    ImportedMaterial imported;
    if (material_id == -1) {
        // glTF's default material, which the description's defaults are.
        imported.name = "glTF default material";
    } else {
        if (material_id < 0 || static_cast<usize>(material_id) >= data_.gltfMaterial.size()) {
            return Err(utils::format("glTF material {} does not exist", material_id));
        }
        const GLTFMaterial &material = data_.gltfMaterial[static_cast<usize>(material_id)];
        render::material::LitMaterialDesc &desc = imported.desc;
        imported.name = material.name;
        desc.base_color = material.pbrMetallicRoughness.baseColorFactor;
        desc.metallic = material.pbrMetallicRoughness.metallicFactor;
        desc.roughness = material.pbrMetallicRoughness.roughnessFactor;
        desc.emissive = material.emissiveFactor;
        desc.occlusion_strength = material.occlusionTexture.strength;
        // KHR_materials_transmission draws as alpha blending, the closest the lit material comes; clearcoat is dropped.
        if (material.alphaMode == BLEND_MODE || material.transmission.transmissionFactor > 0.0F) {
            desc.blend = render::material::MaterialBlend::Translucent;
        } else if (material.alphaMode == MASK_MODE) {
            desc.blend = render::material::MaterialBlend::Masked;
            desc.alpha_cutoff = material.alphaCutoff;
        }
        if (!material.vernonMaterial.empty()) {
            asset::AssetId parent(material.vernonMaterial);
            if (auto valid = parent.validate(); !valid) {
                return Err("glTF material '" + material.name + "': extras.vernon_material: " + valid.unwrap_err());
            }
            desc.parent = std::move(parent);
        }
        const std::array<std::tuple<int, render::TextureContent, Option<ImportedTexture> *>, 5> maps{{
            {material.pbrMetallicRoughness.baseColorTexture.index, render::TextureContent::Color,
             &imported.maps.base_color},
            {material.pbrMetallicRoughness.metallicRoughnessTexture.index, render::TextureContent::Linear,
             &imported.maps.metallic_roughness},
            {material.normalTexture.index, render::TextureContent::Normal, &imported.maps.normal},
            {material.occlusionTexture.index, render::TextureContent::Linear, &imported.maps.occlusion},
            {material.emissiveTexture.index, render::TextureContent::Color, &imported.maps.emissive},
        }};
        for (const auto &[texture, content, map] : maps) {
            auto read = importTexture(texture, content);
            if (!read) {
                return Err("glTF material '" + material.name + "': " + read.unwrap_err());
            }
            *map = std::move(read).unwrap();
        }
    }
    scene_.materials.push_back(std::move(imported));
    return Ok(materials_[material_id] = scene_.materials.size() - 1);
}

Result<ImportedRenderer, std::string> GLTFImporter::importMesh(int mesh_id) {
    const GLTFMesh &mesh = data_.gltfMesh[static_cast<usize>(mesh_id)];
    ImportedRenderer renderer;
    renderer.name = mesh.name;
    const auto cached = meshes_.find(mesh_id);
    if (cached != meshes_.end()) {
        renderer.mesh = cached->second;
    } else {
        auto geometry = importGeometry(mesh_id);
        if (!geometry) {
            return Err(std::move(geometry).unwrap_err());
        }
        scene_.meshes.push_back(std::move(geometry).unwrap());
        renderer.mesh = meshes_[mesh_id] = scene_.meshes.size() - 1;
    }
    for (usize slot = 0; slot < mesh.primitives.size(); ++slot) {
        auto material = importMaterial(mesh.primitives[slot].material);
        if (!material) {
            return Err(std::move(material).unwrap_err());
        }
        renderer.materials[static_cast<u32>(slot)] = material.unwrap();
    }
    return Ok(std::move(renderer));
}

Result<ImportedGeometry, std::string> GLTFImporter::importGeometry(int mesh_id) {
    const GLTFMesh &mesh = data_.gltfMesh[static_cast<usize>(mesh_id)];
    const std::string source = "glTF mesh '" + mesh.name + "'";
    const bool skinned =
        std::any_of(mesh.primitives.begin(), mesh.primitives.end(),
                    [](const GLTFPrimitive &primitive) { return !primitive.attributes.JOINTS.empty(); });
    ImportedMesh imported;
    for (usize slot = 0; slot < mesh.primitives.size(); ++slot) {
        const GLTFPrimitive &primitive = mesh.primitives[slot];
        const Attribute &attributes = primitive.attributes;
        auto positions = readAccessor<f32>(data_, attributes.POSITION, 3);
        if (!positions) {
            return Err(source + ": " + std::move(positions).unwrap_err());
        }
        const std::vector<f32> position = std::move(positions).unwrap();
        const usize vertices = position.size() / 3;
        // Every stream read below must hold one element per vertex.
        std::vector<f32> normals;
        std::vector<f32> uvs;
        std::vector<f32> colors;
        usize color_components = 0;
        std::vector<u32> joints;
        std::vector<f32> weights;
        const auto read = [&](auto &out, int id, usize components) -> Result<Unit, std::string> {
            auto values = readAccessor<typename std::decay_t<decltype(out)>::value_type>(data_, id, components);
            if (!values) {
                return Err(std::move(values).unwrap_err());
            }
            out = std::move(values).unwrap();
            if (out.size() != vertices * components) {
                return Err(utils::format("glTF accessor {} does not hold one element per vertex", id));
            }
            return Ok(unit);
        };
        Result<Unit, std::string> streams = Ok(unit);
        if (attributes.NORMAL != -1) {
            streams = read(normals, attributes.NORMAL, 3);
        }
        if (streams && !attributes.TEXCOORD.empty()) {
            streams = read(uvs, attributes.TEXCOORD.front(), 2);
        }
        if (streams && !attributes.COLOR.empty()) {
            const int id = attributes.COLOR.front();
            color_components = id >= 0 && static_cast<usize>(id) < data_.gltfAccessor.size()
                                   ? elementComponents(data_.gltfAccessor[static_cast<usize>(id)].type)
                                   : 4;
            if (color_components == 3 || color_components == 4) {
                streams = read(colors, id, color_components);
            } else {
                streams = Err(utils::format("glTF accessor {} holds colors of neither 3 nor 4 components", id));
            }
        }
        if (streams && !attributes.JOINTS.empty() && !attributes.WEIGHTS.empty()) {
            streams = read(joints, attributes.JOINTS.front(), 4);
            if (streams) {
                streams = read(weights, attributes.WEIGHTS.front(), 4);
            }
        }
        if (!streams) {
            return Err(source + ": " + std::move(streams).unwrap_err());
        }
        auto triangles = primitiveTriangles(data_, primitive, vertices);
        if (!triangles) {
            return Err(source + ": " + std::move(triangles).unwrap_err());
        }
        if (triangles.unwrap().empty() && primitive.mode < 4) {
            VLogging.getLogger("GLTF").VWarning("{} primitive {} draws points or lines, which meshes do not hold",
                                                source, slot);
        }

        const auto base = static_cast<u32>(imported.points.size());
        for (usize vertex = 0; vertex < vertices; ++vertex) {
            imported.points.emplace_back(position[3 * vertex], position[3 * vertex + 1], position[3 * vertex + 2]);
            if (skinned) {
                imported.joints.push_back(joints.empty()
                                              ? Eigen::Vector4i::Zero()
                                              : Eigen::Vector4i(joints[4 * vertex], joints[4 * vertex + 1],
                                                                joints[4 * vertex + 2], joints[4 * vertex + 3]));
                imported.weights.push_back(weights.empty()
                                               ? Eigen::Vector4f::Zero()
                                               : Eigen::Vector4f(weights[4 * vertex], weights[4 * vertex + 1],
                                                                 weights[4 * vertex + 2], weights[4 * vertex + 3]));
            }
        }
        for (const std::array<u32, 3> &triangle : triangles.unwrap()) {
            std::vector<ImportedMesh::Corner> face;
            for (const u32 vertex : triangle) {
                ImportedMesh::Corner corner{base + vertex, none, none};
                if (!normals.empty()) {
                    corner.normal =
                        Eigen::Vector3f(normals[3 * vertex], normals[3 * vertex + 1], normals[3 * vertex + 2]);
                }
                if (!uvs.empty()) {
                    corner.uv = Eigen::Vector2f(uvs[2 * vertex], uvs[2 * vertex + 1]);
                }
                if (!colors.empty()) {
                    const f32 *color = colors.data() + (color_components * vertex);
                    corner.color =
                        Eigen::Vector4f(color[0], color[1], color[2], color_components == 4 ? color[3] : 1.0F);
                }
                face.push_back(corner);
            }
            imported.addFace(std::move(face), static_cast<u32>(slot));
        }
        imported.slot_names.push_back(
            primitive.material == -1 ? std::string() : data_.gltfMaterial[static_cast<usize>(primitive.material)].name);
    }

    auto description = describeImportedMesh(imported, source);
    if (!description) {
        return Err(std::move(description).unwrap_err());
    }
    geometry::SurfaceMesh built = std::move(description).unwrap();
    // glTF draws a mesh without normals flat, so they are loaded data rather than an operator's derived output.
    if (!built.attributes().has(geometry::attributes::normal.name)) {
        built.buildRadialEdgeAdjacency();
        auto flat = geometry::ComputeNormals(0.0F).run(built);
        built.releaseRadialEdgeAdjacency();
        if (!flat) {
            return Err(source + ": " + std::move(flat).unwrap_err());
        }
    }
    auto geometry = buildGeometry(std::move(built));
    if (!geometry) {
        return Err(source + ": " + std::move(geometry).unwrap_err());
    }
    return Ok(ImportedGeometry{mesh.name, std::move(geometry).unwrap()});
}

Result<Unit, std::string> GLTFImporter::importNode(int node_id, Option<usize> parent) {
    if (node_id < 0 || static_cast<usize>(node_id) >= data_.gltfNode.size()) {
        return Err(utils::format("glTF node {} does not exist", node_id));
    }
    const GLTFNode &node = data_.gltfNode[static_cast<usize>(node_id)];
    ImportedNode imported;
    imported.name = node.name;
    imported.parent = parent;
    if (node.kind == GLTFTransformKind::Matrix) {
        auto transform =
            utils::AffineTransform<f64, 3>::from(node.transform.block<3, 3>(0, 0), node.transform.block<3, 1>(0, 3));
        if (!transform) {
            return Err("glTF node '" + node.name + "' has no invertible matrix");
        }
        imported.parent_from_local = std::move(transform).unwrap();
    } else {
        auto rotation = utils::Rotation<f64, 3>::nearest(node.rotation.normalized().toRotationMatrix());
        if (!rotation) {
            return Err("glTF node '" + node.name + "' has no rotation");
        }
        auto transform =
            utils::VectorScaleTransform<f64, 3>::from(std::move(rotation).unwrap(), node.scale, node.translation);
        if (!transform) {
            return Err("glTF node '" + node.name + "' has a zero or non-finite scale");
        }
        imported.parent_from_local = std::move(transform).unwrap();
    }
    if (node.mesh_index != -1) {
        auto renderer = importMesh(node.mesh_index);
        if (!renderer) {
            return Err(std::move(renderer).unwrap_err());
        }
        imported.renderers.push_back(std::move(renderer).unwrap());
    }
    const usize index = scene_.nodes.size();
    nodes_[node_id] = index;
    scene_.nodes.push_back(std::move(imported));
    for (const int child : node.children) {
        node_parent_[child] = node_id;
        auto handled = importNode(child, index);
        if (!handled) {
            return handled;
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> GLTFImporter::importSkins() {
    for (int node_id = 0; node_id < static_cast<int>(data_.gltfNode.size()); ++node_id) {
        const auto node = nodes_.find(node_id);
        const int skin_id = data_.gltfNode[static_cast<usize>(node_id)].skin;
        if (node == nodes_.end() || skin_id == -1 || scene_.nodes[node->second].renderers.empty()) {
            continue;
        }
        if (skin_id < 0 || static_cast<usize>(skin_id) >= data_.gltfSkin.size()) {
            return Err(utils::format("glTF skin {} does not exist", skin_id));
        }
        const auto [skin, added] = skins_.emplace(skin_id, scene_.skins.size());
        if (added) {
            const GLTFSkin &gltf_skin = data_.gltfSkin[static_cast<usize>(skin_id)];
            ImportedSkin imported;
            for (const int joint : gltf_skin.joints) {
                imported.joints.push_back(nodes_.at(joint));
            }
            if (gltf_skin.inverseBindMatrices != -1) {
                auto values = readAccessor<f64>(data_, gltf_skin.inverseBindMatrices, 16);
                if (!values) {
                    return Err("glTF skin '" + gltf_skin.name + "': " + std::move(values).unwrap_err());
                }
                const std::vector<f64> &numbers = values.unwrap();
                for (usize first = 0; first + 16 <= numbers.size(); first += 16) {
                    imported.inverse_binds.emplace_back(Eigen::Map<const Eigen::Matrix4d>(numbers.data() + first));
                }
            }
            scene_.skins.push_back(std::move(imported));
        }
        scene_.nodes[node->second].renderers.front().skin = skin->second;
    }
    return Ok(unit);
}

int GLTFImporter::findClosestCommonRoot(const std::vector<int> &joints) const {
    // ancestors of first joint
    std::unordered_set<int> common;
    int node = joints[0];
    common.insert(node);
    while (node_parent_.count(node) != 0) {
        node = node_parent_.at(node);
        common.insert(node);
    }

    // intersect with others
    for (size_t i = 1; i < joints.size(); ++i) {
        std::unordered_set<int> cur;
        int idx = joints[i];
        cur.insert(idx);
        while (node_parent_.count(idx) != 0) {
            idx = node_parent_.at(idx);
            cur.insert(idx);
        }

        std::unordered_set<int> next;
        for (int ancestor : common) {
            if (cur.count(ancestor) != 0) {
                next.insert(ancestor);
            }
        }
        common = std::move(next);
    }

    // pick deepest common ancestor
    int root = joints[0];
    while (common.count(root) == 0) {
        root = node_parent_.at(root);
    }

    return root;
}

int GLTFImporter::findSkinRoot(int skin_idx) const {
    int root = data_.gltfSkin[skin_idx].skeleton;
    if (root == -1 && !data_.gltfSkin[skin_idx].joints.empty()) {
        root = findClosestCommonRoot(data_.gltfSkin[skin_idx].joints);
    }
    return root;
}

void GLTFImporter::importSkeletons() {
    // Algorithm:
    //   1. Find root per skin (findSkinRoot)
    //   2. Group skins by ancestor relationship + joint overlap
    //   3. Collect relevant nodes: upward (intermediates) + downward (end bones) + anim targets
    //   4. List the joints in DFS order, so each joint's parent is its parent node

    // Collect animation target node indices
    std::unordered_set<int> anim_targets;
    for (const auto &anim : data_.gltfAnimation) {
        for (const auto &channel : anim.channels) {
            if (channel.node >= 0 && channel.node < static_cast<int>(data_.gltfNode.size())) {
                anim_targets.insert(channel.node);
            }
        }
    }

    // Step 1: find root per skin
    struct SkinGroup {
        int root{-1};
        std::unordered_set<int> joints;
    };
    std::vector<SkinGroup> groups;

    auto is_ancestor = [&](int ancestor, int descendant) -> bool {
        int cur = descendant;
        while (node_parent_.count(cur) != 0) {
            cur = node_parent_.at(cur);
            if (cur == ancestor) {
                return true;
            }
        }
        return false;
    };

    auto depth_of = [&](int node_idx) -> int {
        int depth = 0;
        int cur = node_idx;
        while (node_parent_.count(cur) != 0) {
            cur = node_parent_.at(cur);
            ++depth;
        }
        return depth;
    };

    for (int skin_idx = 0; skin_idx < static_cast<int>(data_.gltfSkin.size()); ++skin_idx) {
        const auto &skin = data_.gltfSkin[skin_idx];
        if (skin.joints.empty()) {
            continue;
        }
        int root = findSkinRoot(skin_idx);
        std::unordered_set<int> joint_set(skin.joints.begin(), skin.joints.end());

        // Step 2: try to merge into an existing group
        bool merged = false;
        for (auto &group : groups) {
            bool ancestor_related =
                (group.root == root) || is_ancestor(group.root, root) || is_ancestor(root, group.root);
            if (!ancestor_related) {
                continue;
            }
            // Check joint overlap
            bool overlaps = false;
            for (int jnt : joint_set) {
                if (group.joints.count(jnt)) {
                    overlaps = true;
                    break;
                }
            }
            if (overlaps || group.root == root) {
                group.joints.insert(joint_set.begin(), joint_set.end());
                if (depth_of(root) < depth_of(group.root)) {
                    group.root = root;
                }
                merged = true;
                break;
            }
        }
        if (!merged) {
            groups.push_back({root, std::move(joint_set)});
        }
    }

    for (const auto &group : groups) {
        // Step 3: collect relevant nodes
        std::unordered_set<int> relevant;

        // Pass 1 (upward): walk from each joint to root, mark intermediates
        for (int jnt : group.joints) {
            int cur = jnt;
            while (cur != -1 && !relevant.count(cur)) {
                relevant.insert(cur);
                if (cur == group.root) {
                    break;
                }
                auto pit = node_parent_.find(cur);
                cur = (pit != node_parent_.end()) ? pit->second : -1;
            }
        }
        relevant.insert(group.root);

        // Pass 2 (downward): include mesh-less children of relevant nodes (end bones)
        // and animation targets. Use a worklist to handle chains of end bones.
        std::vector<int> worklist(relevant.begin(), relevant.end());
        for (size_t wi = 0; wi < worklist.size(); ++wi) {
            int node_idx = worklist[wi];
            for (int child : data_.gltfNode[node_idx].children) {
                if (relevant.count(child)) {
                    continue;
                }
                bool is_bone_like = (data_.gltfNode[child].mesh_index == -1);
                bool is_anim_target = anim_targets.count(child) > 0;
                if (is_bone_like || is_anim_target) {
                    relevant.insert(child);
                    worklist.push_back(child);
                }
            }
        }

        // Step 4: list the joints parents first, in DFS order from the root
        ImportedSkeleton skeleton;
        std::function<void(int, Option<usize>)> build_dfs = [&](int node_idx, Option<usize> parent) {
            if (!relevant.count(node_idx)) {
                return;
            }
            const usize joint = skeleton.joints.size();
            skeleton.joints.push_back({nodes_.at(node_idx), parent});
            for (int child : data_.gltfNode[node_idx].children) {
                build_dfs(child, joint);
            }
        };
        build_dfs(group.root, none);
        scene_.skeletons.push_back(std::move(skeleton));
    }
}

Result<Unit, std::string> GLTFImporter::importClips() {
    for (const GLTFAnimation &animation : data_.gltfAnimation) {
        ImportedClip &clip = scene_.clips.emplace_back();
        clip.name = animation.name;
        for (const AnimationChannel &channel : animation.channels) {
            const auto node = nodes_.find(channel.node);
            if (node == nodes_.end()) {
                continue;
            }
            KeyFrame key_frame;
            if (channel.path == "translation") {
                key_frame.channel = TransformChannel::Translation;
            } else if (channel.path == "scale") {
                key_frame.channel = TransformChannel::Scale;
            } else if (channel.path == "rotation") {
                key_frame.channel = TransformChannel::Rotation;
            } else {
                continue;
            }
            if (channel.sampler < 0 || static_cast<usize>(channel.sampler) >= animation.samplers.size()) {
                return Err(
                    utils::format("glTF animation '{}' names a missing sampler {}", animation.name, channel.sampler));
            }
            const AnimationSampler &sampler = animation.samplers[static_cast<usize>(channel.sampler)];
            key_frame.interpolation = sampler.interpolation;
            auto times = readAccessor<f32>(data_, sampler.input, 1);
            if (!times) {
                return Err("glTF animation '" + animation.name + "': " + std::move(times).unwrap_err());
            }
            key_frame.timeStamp = std::move(times).unwrap();
            if (std::adjacent_find(key_frame.timeStamp.begin(), key_frame.timeStamp.end(), std::greater_equal<>()) !=
                key_frame.timeStamp.end()) {
                return Err("glTF animation '" + animation.name + "' has key times that do not increase");
            }
            const usize components = key_frame.channel == TransformChannel::Rotation ? 4 : 3;
            auto values = readAccessor<f32>(data_, sampler.output, components);
            if (!values) {
                return Err("glTF animation '" + animation.name + "': " + std::move(values).unwrap_err());
            }
            const std::vector<f32> &numbers = values.unwrap();
            const bool cubic = key_frame.interpolation == InterpolationType::CubicSpline;
            // A cubic spline stores (in-tangent, value, out-tangent) per key.
            const usize per_key = cubic ? 3 : 1;
            if (key_frame.timeStamp.empty() || numbers.size() != key_frame.timeStamp.size() * per_key * components) {
                return Err(utils::format("glTF animation '{}' has {} key times and {} output numbers", animation.name,
                                         key_frame.timeStamp.size(), numbers.size()));
            }
            const auto element = [&](usize index) {
                return Eigen::VectorXf(Eigen::Map<const Eigen::VectorXf>(numbers.data() + index * components,
                                                                         static_cast<Eigen::Index>(components)));
            };
            for (usize key = 0; key < key_frame.timeStamp.size(); ++key) {
                if (cubic) {
                    key_frame.in_tangent.push_back(element(3 * key));
                    key_frame.transform.push_back(element(3 * key + 1));
                    key_frame.out_tangent.push_back(element(3 * key + 2));
                } else {
                    key_frame.transform.push_back(element(key));
                }
            }
            clip.channels.push_back({node->second, std::move(key_frame)});
        }
    }
    return Ok(unit);
}

Result<ImportedScene, std::string> GLTFImporter::import() && {
    for (const GLTFScene &scene : data_.gltfScene) {
        for (const int node : scene.nodes_index) {
            auto handled = importNode(node, none);
            if (!handled) {
                return Err(std::move(handled).unwrap_err());
            }
        }
    }
    for (const GLTFSkin &skin : data_.gltfSkin) {
        std::vector<int> nodes = skin.joints;
        if (skin.skeleton != -1) {
            nodes.push_back(skin.skeleton);
        }
        for (const int node : nodes) {
            if (nodes_.count(node) == 0) {
                return Err(utils::format("glTF skin '{}' names node {}, which no scene holds", skin.name, node));
            }
        }
    }
    auto skins = importSkins();
    if (!skins) {
        return Err(std::move(skins).unwrap_err());
    }
    importSkeletons();
    auto clips = importClips();
    if (!clips) {
        return Err(std::move(clips).unwrap_err());
    }
    return Ok(std::move(scene_));
}

} // namespace vernon
