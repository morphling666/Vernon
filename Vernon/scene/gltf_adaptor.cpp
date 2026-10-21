#include "gltf_adaptor.h"
#include "asset/asset_service.h"
#include "geometry/algorithm/compute_normals.h"
#include "logger/logger.h"
#include "render/texture/asset/texture_asset_provider.h"
#include "scene/imported_mesh.h"
#include "scene/material_import.h"
#include "utils/format.hpp"
#include <algorithm>
#include <array>
#include <cstring>
#include <functional>
#include <numeric>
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

Option<render::material::MaterialTexture> GLTFSceneAdaptor::importTexture(int texture_id,
                                                                          render::TextureContent content) {
    if (texture_id == -1) {
        return std::nullopt;
    }
    const int image_source = data_.gltfTexture[texture_id].source;
    if (image_source < 0 || static_cast<usize>(image_source) >= data_.gltfImage.size()) {
        VERNON_PANIC("glTF texture references an invalid image");
    }
    const auto &image = data_.gltfImage[static_cast<usize>(image_source)];
    auto texture_provider = asset::AssetService::provider<render::Texture2DProvider>();
    if (!texture_provider) {
        VERNON_PANIC("Failed to query Texture2DProvider: {}", texture_provider.unwrap_err());
    }
    auto &provider = texture_provider.unwrap().get();
    const render::SamplerDescriptor2D &sampler = textureSampler(data_, data_.gltfTexture[texture_id].sampler);
    Result<asset::AssetHandle<render::Texture2D>, std::string> imported = Err("glTF image has no source");
    if (image.bufferView != -1) {
        const auto &view = data_.gltfBufferView[static_cast<usize>(image.bufferView)];
        const auto *encoded = reinterpret_cast<const u8 *>(
            data_.gltfBufferData[static_cast<usize>(view.buffer)].data() + view.byteOffset);
        imported = provider.import(encoded, static_cast<usize>(view.byteLength), sampler, {content, false});
    } else if (!image.uri.empty()) {
        imported = provider.import(image.uri, sampler, {content, false});
    }
    return importedTexture(std::move(imported), sampler, image.uri.empty() ? "embedded glTF image" : image.uri);
}

MaterialRef GLTFSceneAdaptor::importMaterial(int material_id) {
    const auto cached = materials_.find(material_id);
    if (cached != materials_.end()) {
        return cached->second;
    }
    render::material::LitMaterialDesc desc;
    if (material_id == -1) {
        // glTF's default material, which the description's defaults are.
        return materials_[material_id] =
                   importedMaterial(render::material::makeLitMaterial(desc), "glTF default material");
    }
    const auto &material = data_.gltfMaterial[material_id];
    desc.base_color = material.pbrMetallicRoughness.baseColorFactor;
    desc.metallic = material.pbrMetallicRoughness.metallicFactor;
    desc.roughness = material.pbrMetallicRoughness.roughnessFactor;
    desc.emissive = material.emissiveFactor;
    desc.occlusion_strength = material.occlusionTexture.strength;
    desc.base_color_map = importTexture(material.pbrMetallicRoughness.baseColorTexture.index);
    desc.metallic_roughness_map =
        importTexture(material.pbrMetallicRoughness.metallicRoughnessTexture.index, render::TextureContent::Linear);
    desc.normal_map = importTexture(material.normalTexture.index, render::TextureContent::Normal);
    desc.occlusion_map = importTexture(material.occlusionTexture.index, render::TextureContent::Linear);
    desc.emissive_map = importTexture(material.emissiveTexture.index);
    // KHR_materials_transmission draws as alpha blending, the closest the lit material comes; clearcoat is dropped.
    if (material.alphaMode == BLEND_MODE || material.transmission.transmissionFactor > 0.0F) {
        desc.blend = render::material::MaterialBlend::Translucent;
    } else if (material.alphaMode == MASK_MODE) {
        desc.blend = render::material::MaterialBlend::Masked;
        desc.alpha_cutoff = material.alphaCutoff;
    }
    return materials_[material_id] = importedMaterial(render::material::makeLitMaterial(desc), material.name);
}

Result<MeshComponent *, std::string> GLTFSceneAdaptor::importMesh(Object &object, int mesh_id) {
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
    auto *component = object.addGeometryComponent<MeshComponent>(mesh.name);
    auto added = component->build(std::move(built), document_);
    if (!added) {
        return Err(source + ": " + std::move(added).unwrap_err());
    }
    for (usize slot = 0; slot < mesh.primitives.size(); ++slot) {
        component->setMaterial(importMaterial(mesh.primitives[slot].material), static_cast<u32>(slot));
    }
    return Ok(component);
}

void GLTFSceneAdaptor::fillSkinInvBindMatrices(int skin_idx) {
    int inv_bind_idx = data_.gltfSkin[skin_idx].inverseBindMatrices;
    if (inv_bind_idx == -1) {
        // may be not exist
        return;
    }
    int buffer_view = data_.gltfAccessor[inv_bind_idx].bufferView;
    int buffer = data_.gltfBufferView[buffer_view].buffer;
    int byte_stride = data_.gltfBufferView[buffer_view].byteStride;
    size_t offset = data_.gltfAccessor[inv_bind_idx].byteOffset + data_.gltfBufferView[buffer_view].byteOffset;
    assert(data_.gltfAccessor[inv_bind_idx].componentType == FLOAT);
    auto *data = reinterpret_cast<const float *>(data_.gltfBufferData[buffer].data() + offset);
    int stride = 16;
    if (byte_stride != -1) {
        stride = byte_stride / sizeof(float);
    }

    std::vector<Eigen::Matrix4f> inv_bind_matrices;
    for (int idx = 0; idx < data_.gltfAccessor[inv_bind_idx].count; ++idx) {
        if (data_.gltfAccessor[inv_bind_idx].type == MAT4) {
            Eigen::Matrix4f mat;
            for (int row = 0; row < 4; ++row) {
                for (int col = 0; col < 4; ++col) {
                    mat(col, row) = data[row * 4 + col];
                }
            }
            inv_bind_matrices.emplace_back(mat);
            data += stride;
        }
    }

    skin_invbind[skin_idx] = std::move(inv_bind_matrices);
}

void GLTFSceneAdaptor::fillAnimationSamperInputData(int input_idx, KeyFrame &keyFrame) {
    int input_buffer_view = data_.gltfAccessor[input_idx].bufferView;
    int input_buffer = data_.gltfBufferView[input_buffer_view].buffer;
    int input_byte_stride = data_.gltfBufferView[input_buffer_view].byteStride;
    size_t input_offset = data_.gltfAccessor[input_idx].byteOffset + data_.gltfBufferView[input_buffer_view].byteOffset;
    // cout << "input type=" << data_.gltfAccessor[input_idx].componentType << " "
    //     << data_.gltfAccessor[input_idx].type << endl;
    assert(data_.gltfAccessor[input_idx].componentType == FLOAT);
    int stride = 1;
    if (input_byte_stride != -1)
        stride = input_byte_stride / sizeof(float);
    const float *input_data = reinterpret_cast<const float *>(data_.gltfBufferData[input_buffer].data() + input_offset);
    keyFrame.timeStamp.resize(data_.gltfAccessor[input_idx].count);
    for (int l = 0; l < data_.gltfAccessor[input_idx].count; ++l) {
        if (data_.gltfAccessor[input_idx].type == SCALAR) {
            float timestamp = input_data[0];
            keyFrame.timeStamp[l] = timestamp;
            input_data += stride;
            // cout << "frame=" << timestamp << endl;
        }
    }
}

void GLTFSceneAdaptor::fillAnimationSamperOutputData(int output_idx, KeyFrame &keyFrame) {
    int output_buffer_view = data_.gltfAccessor[output_idx].bufferView;
    int output_buffer = data_.gltfBufferView[output_buffer_view].buffer;
    int output_byte_stride = data_.gltfBufferView[output_buffer_view].byteStride;
    size_t output_offset =
        data_.gltfAccessor[output_idx].byteOffset + data_.gltfBufferView[output_buffer_view].byteOffset;
    // cout << "output type=" << data_.gltfAccessor[output_idx].componentType << " "
    //     << data_.gltfAccessor[output_idx].type << endl;
    assert(data_.gltfAccessor[output_idx].componentType == FLOAT);

    const float *output_data =
        reinterpret_cast<const float *>(data_.gltfBufferData[output_buffer].data() + output_offset);
    keyFrame.transform.resize(data_.gltfAccessor[output_idx].count);
    for (int l = 0; l < data_.gltfAccessor[output_idx].count; ++l) {
        int stride = 0;
        if (data_.gltfAccessor[output_idx].type == VEC3) {
            Vector3f output_frame(output_data[0], output_data[1], output_data[2]);
            keyFrame.transform[l] = output_frame;
            stride = 3;
        } else if (data_.gltfAccessor[output_idx].type == VEC4) {
            Vector4f output_frame(output_data[0], output_data[1], output_data[2], output_data[3]);
            keyFrame.transform[l] = output_frame;
            stride = 4;
        }
        // cout << "trans=" << keyFrame.transform[l] << endl;
        if (output_byte_stride != -1)
            stride = output_byte_stride / sizeof(float);
        output_data += stride;
    }
}

Result<Unit, std::string> GLTFSceneAdaptor::recursiveNodeHandle(int node_id, Object *parent) {
    const GLTFNode &node = data_.gltfNode[node_id];
    int node_size = node.children.size();

    Eigen::Vector3f translation = node.translation.cast<f32>();
    Eigen::Vector3f scale = node.scale.cast<f32>();
    Eigen::Matrix3f rotation = node.rotation.toRotationMatrix().cast<f32>();
    if (node.kind == GLTFTransformKind::Matrix) {
        // decompose
        auto [t, r, s] = utils::decomposeTransform<float, 3>(node.transform.cast<f32>());
        translation = std::move(t);
        rotation = std::move(r);
        scale = std::move(s);
    }
    std::shared_ptr<Object> obj = std::make_shared<Object>(node.name);
    obj->setRelativeFrame(translation, rotation);
    obj->setLocalScale(scale);

    MeshComponent *mesh_comp = nullptr;
    if (node.mesh_index != -1) {
        auto imported = importMesh(*obj, node.mesh_index);
        if (!imported) {
            return Err(std::move(imported).unwrap_err());
        }
        mesh_comp = imported.unwrap();
        if (node.skin != -1) {
            fillSkinInvBindMatrices(node.skin);
            skin_map[node_id] = node.skin;
        }
    }
    // record (index, (obj, mesh)) mapping
    node_map[node_id] = {obj, mesh_comp};
    // update transform tree
    if (parent != nullptr) {
        obj->setTransformParent(parent);
    }

    // add child node
    for (int i = 0; i < node_size; ++i) {
        int child_id = node.children[i];
        node_parent_[child_id] = node_id;
        auto child = recursiveNodeHandle(child_id, obj.get());
        if (!child) {
            return child;
        }
    }
    return Ok(unit);
}

int GLTFSceneAdaptor::findClosestCommonRoot(const std::vector<int> &joints) const {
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

int GLTFSceneAdaptor::findSkinRoot(int skin_idx) const {
    int root = data_.gltfSkin[skin_idx].skeleton;
    if (root == -1 && !data_.gltfSkin[skin_idx].joints.empty()) {
        root = findClosestCommonRoot(data_.gltfSkin[skin_idx].joints);
    }
    return root;
}

void GLTFSceneAdaptor::buildSkinComponent(int skin_idx, MeshComponent *mesh) {
    auto iter = skin_components.find(skin_idx);
    if (iter != skin_components.end()) {
        // already build
        mesh->setSkin(iter->second);
        return;
    }

    int root_idx = findSkinRoot(skin_idx);
    utils::Transform3f *skeleton = nullptr;
    std::vector<utils::Transform3f *> joints;
    for (const auto &node_id : data_.gltfSkin[skin_idx].joints) {
        joints.emplace_back(node_map[node_id].first.get());
    }

    if (root_idx != -1) {
        skeleton = node_map[root_idx].first.get();
    }
    if (!skin_invbind.count(skin_idx)) {
        // may not give invbind
        skin_components[skin_idx] =
            std::make_shared<SkinComponent>(std::move(joints), skeleton, data_.gltfSkin[skin_idx].name);
    } else {
        skin_components[skin_idx] = std::make_shared<SkinComponent>(std::move(joints), skin_invbind[skin_idx], skeleton,
                                                                    data_.gltfSkin[skin_idx].name);
    }

    // add joint to skin map
    for (const auto &node_id : data_.gltfSkin[skin_idx].joints) {
        joint_skin_map[node_id].insert(skin_components[skin_idx].get());
    }
    mesh->setSkin(skin_components[skin_idx]);
}

Result<AssetsData, std::string> GLTFSceneAdaptor::buildAssetsData() {
    AssetsData assets_data;

    // Process scenes: create Objects and attach per-skin SkinComponents
    for (size_t i = 0; i < data_.gltfScene.size(); ++i) {
        for (size_t j = 0; j < data_.gltfScene[i].nodes_index.size(); ++j) {
            int node_idx = data_.gltfScene[i].nodes_index[j];
            auto handled = recursiveNodeHandle(node_idx);
            if (!handled) {
                return Err(std::move(handled).unwrap_err());
            }
        }
    }

    // build skin data if exist
    for (const auto &[node_id, skin_id] : skin_map) {
        buildSkinComponent(skin_id, node_map[node_id].second);
    }

    // Build Skeleton from skins (if any) and register it.
    // Algorithm:
    //   1. Find root per skin (findSkinRoot)
    //   2. Group skins by ancestor relationship + joint overlap
    //   3. Collect relevant nodes: upward (intermediates) + downward (end bones) + anim targets
    //   4. Build JointHierarchy in DFS order

    std::vector<std::shared_ptr<Skeleton>> skeletons;
    if (!data_.gltfSkin.empty()) {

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

        /// FIXME: Handle other groups, Use the first group (primary skeleton for this asset) now
        if (!groups.empty()) {
            for (const auto &group : groups) {
                // create skeleton for this group
                auto skeleton = std::make_shared<Skeleton>();
                std::unordered_map<Object *, Object *> parent_map;
                std::unordered_map<Object *, std::unordered_set<SkinComponent *>> skins;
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

                // Step 4: build parent-child relationship in DFS order from root
                std::function<void(int, Object *)> build_dfs = [&](int node_idx, Object *parent) {
                    if (!relevant.count(node_idx)) {
                        return;
                    }
                    Object *node = node_map[node_idx].first.get();
                    parent_map[node] = parent;
                    skins[node].insert(joint_skin_map[node_idx].begin(), joint_skin_map[node_idx].end());

                    for (int child : data_.gltfNode[node_idx].children) {
                        build_dfs(child, node);
                    }
                };
                build_dfs(group.root, nullptr);

                skeleton->build(parent_map, skins);
                skeletons.push_back(skeleton);
            }
        }
    }
    for (auto &[node_id, node] : node_map) {
        assets_data.nodes.push_back(node);
    }
    if (!skeletons.empty()) {

        // Build keyframes using joint indices into the Skeleton
        std::vector<AnimationClip> anim_clips;
        for (size_t i = 0; i < data_.gltfAnimation.size(); ++i) {
            AnimationClip &clip = anim_clips.emplace_back();
            clip.name = data_.gltfAnimation[i].name;

            for (size_t j = 0; j < data_.gltfAnimation[i].channels.size(); ++j) {
                const auto &channel = data_.gltfAnimation[i].channels[j];
                const auto &sampler = data_.gltfAnimation[i].samplers[channel.sampler];

                if (channel.node < 0 || channel.node >= static_cast<int>(data_.gltfNode.size())) {
                    continue;
                }
                // {skeleton_id, joint_idx}
                std::unordered_map<i32, i32> joint_idx_map;
                for (i32 skeleton_id = 0; skeleton_id < static_cast<i32>(skeletons.size()); ++skeleton_id) {
                    const auto &skeleton = skeletons[skeleton_id];
                    int joint_idx = skeleton->getJointId(data_.gltfNode[channel.node].name);
                    if (joint_idx != -1) {
                        joint_idx_map[skeleton_id] = joint_idx;
                    }
                }

                KeyFrame key_frame;
                key_frame.interpolation = sampler.interpolation;
                fillAnimationSamperInputData(sampler.input, key_frame);
                fillAnimationSamperOutputData(sampler.output, key_frame);
                key_frame.joint_index = std::move(joint_idx_map);

                if (channel.path == "translation") {
                    key_frame.channel = TransformChannel::Translation;
                } else if (channel.path == "scale") {
                    key_frame.channel = TransformChannel::Scale;
                } else if (channel.path == "rotation") {
                    key_frame.channel = TransformChannel::Rotation;
                } else {
                    continue;
                }

                clip.key_frames.emplace_back(std::move(key_frame));
            }
        }
        assets_data.skeletons = std::move(skeletons);
        assets_data.clips = std::move(anim_clips);
    }
    return Ok(std::move(assets_data));
}

Result<Unit, std::string> GLTFSceneAdaptor::addToScene(Scene *scene, SkinAnimationSystem *anim_sys) {
    auto built = buildAssetsData();
    if (!built) {
        return Err(std::move(built).unwrap_err());
    }
    AssetsData assets = std::move(built).unwrap();
    for (auto &[object, mesh] : assets.nodes) {
        scene->addObject(object);
    }
    if (anim_sys != nullptr && !assets.skeletons.empty()) {
        anim_sys->setSkeleton(assets.skeletons);
        if (!assets.clips.empty()) {
            anim_sys->setAnimationClips(std::move(assets.clips));
        }
    }
    return Ok(unit);
}

void GLTFSceneAdaptor::addAnimationsToScene(Scene *scene, SkinAnimationSystem *anim_sys,
                                            const JointNameResolver *resolver) {
    if (anim_sys == nullptr || data_.gltfAnimation.empty()) {
        return;
    }

    const auto &skeletons = anim_sys->getSkeletons();
    if (skeletons.empty()) {
        VLogging.getLogger("GLTF").VWarning("addAnimationsToScene: no skeleton set on SkinAnimationSystem");
        return;
    }

    // Default resolver for exact-match when none provided
    JointNameResolver default_resolver;
    if (resolver == nullptr) {
        resolver = &default_resolver;
    }

    // Build animation clips, resolving GLTF node names to skeleton joint indices
    std::vector<AnimationClip> anim_clips;
    for (size_t i = 0; i < data_.gltfAnimation.size(); ++i) {
        AnimationClip &clip = anim_clips.emplace_back();
        clip.name = data_.gltfAnimation[i].name;

        for (size_t j = 0; j < data_.gltfAnimation[i].channels.size(); ++j) {
            const auto &channel = data_.gltfAnimation[i].channels[j];
            const auto &sampler = data_.gltfAnimation[i].samplers[channel.sampler];

            if (channel.node < 0 || channel.node >= static_cast<int>(data_.gltfNode.size())) {
                continue;
            }

            const std::string &anim_joint_name = data_.gltfNode[channel.node].name;

            std::unordered_map<i32, i32> joint_idx_map;
            for (i32 skeleton_id = 0; skeleton_id < static_cast<i32>(skeletons.size()); ++skeleton_id) {
                const auto &skeleton = skeletons[skeleton_id];
                int joint_idx = resolver->resolve(anim_joint_name, *skeleton);
                if (joint_idx != -1) {
                    joint_idx_map[skeleton_id] = joint_idx;
                }
            }

            KeyFrame key_frame;
            key_frame.interpolation = sampler.interpolation;
            fillAnimationSamperInputData(sampler.input, key_frame);
            fillAnimationSamperOutputData(sampler.output, key_frame);
            key_frame.joint_index = std::move(joint_idx_map);

            if (channel.path == "translation") {
                key_frame.channel = TransformChannel::Translation;
            } else if (channel.path == "scale") {
                key_frame.channel = TransformChannel::Scale;
            } else if (channel.path == "rotation") {
                key_frame.channel = TransformChannel::Rotation;
            } else {
                continue;
            }

            clip.key_frames.emplace_back(std::move(key_frame));
        }
    }

    if (!anim_clips.empty()) {
        anim_sys->addAnimationClips(std::move(anim_clips));
    }
}

} // namespace vernon
