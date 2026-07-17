#include "gltf_adaptor.h"
#include "logger/logger.h"
#include "scene/assets.h"
#include <unordered_map>
#include <unordered_set>

using namespace std;
using namespace Eigen;

namespace vernon {

int GLTFSceneAdaptor::fillPositionData(int pos_idx, std::unordered_map<VertexId, VertexAttr> &vertex_attr,
                                       VertexId vid_base) {
    int pos_buffer_view = data_.gltfAccessor[pos_idx].bufferView;
    int pos_buffer = data_.gltfBufferView[pos_buffer_view].buffer;
    int pos_byte_stride = data_.gltfBufferView[pos_buffer_view].byteStride;
    size_t pos_offset = data_.gltfAccessor[pos_idx].byteOffset + data_.gltfBufferView[pos_buffer_view].byteOffset;
    assert(data_.gltfAccessor[pos_idx].componentType == FLOAT);

    const float *pos_data = reinterpret_cast<const float *>(data_.gltfBufferData[pos_buffer].data() + pos_offset);
    int vert_idx = 0;
    cout << "pos stride=" << pos_byte_stride << endl;
    int stride = 3;
    if (pos_byte_stride != -1)
        stride = pos_byte_stride / sizeof(float);
    for (int l = 0; l < data_.gltfAccessor[pos_idx].count; ++l) {
        assert(data_.gltfAccessor[pos_idx].type == VEC3);
        Vector3f position(pos_data[0], pos_data[1], pos_data[2]);
        vertex_attr[vid_base + vert_idx].setAttr<f32>(VertexAttrTag(VertexAttrTag::Position), position);
        pos_data += stride;
        ++vert_idx;
    }
    cout << "total vert=" << vert_idx << endl;
    return vert_idx;
}

void GLTFSceneAdaptor::fillFaceIndex(int indices_idx, geometry::DeformableMesh *mesh,
                                     const std::unordered_map<VertexId, VertexAttr> &vertex_attr, VertexId vid_base,
                                     const std::string &mesh_group_name) {
    int indices_buffer_view = data_.gltfAccessor[indices_idx].bufferView;
    int indices_buffer = data_.gltfBufferView[indices_buffer_view].buffer;
    int indices_byte_stride = data_.gltfBufferView[indices_buffer_view].byteStride;
    size_t indices_offset =
        data_.gltfAccessor[indices_idx].byteOffset + data_.gltfBufferView[indices_buffer_view].byteOffset;

    auto *desc = mesh->getDescriptor();
    // add vertex first
    for (const auto &attr : vertex_attr) {
        desc->addVertex(attr.first, attr.second.getAttr<f32>(VertexAttrTag(VertexAttrTag::Position)));
    }
    cout << "face stride=" << indices_byte_stride << ",acc off=" << data_.gltfAccessor[indices_idx].byteOffset << endl;
    int stride = 3;
    if (data_.gltfAccessor[indices_idx].componentType == UNSIGNED_SHORT) {
        const unsigned short *indices_data =
            reinterpret_cast<const unsigned short *>(data_.gltfBufferData[indices_buffer].data() + indices_offset);

        if (indices_byte_stride != -1)
            stride = indices_byte_stride / sizeof(unsigned short);
        for (int l = 0; l < data_.gltfAccessor[indices_idx].count; l += 3) {
            if (data_.gltfAccessor[indices_idx].type == SCALAR) {
                vector<int> vert(3, 0);
                vert[0] = indices_data[0] + vid_base;
                vert[1] = indices_data[1] + vid_base;
                vert[2] = indices_data[2] + vid_base;
                // add face
                desc->addFace(vert, vertex_attr, mesh_group_name);
                indices_data += stride;
            }
        }
    } else if (data_.gltfAccessor[indices_idx].componentType == UNSIGNED_INT) {
        const unsigned int *indices_data =
            reinterpret_cast<const unsigned int *>(data_.gltfBufferData[indices_buffer].data() + indices_offset);
        cout << "size=" << data_.gltfBufferView[indices_buffer_view].byteLength << ",off=" << indices_offset << endl;
        if (indices_byte_stride != -1)
            stride = indices_byte_stride / sizeof(unsigned int);
        for (int l = 0; l < data_.gltfAccessor[indices_idx].count; l += 3) {
            if (data_.gltfAccessor[indices_idx].type == SCALAR) {
                vector<int> vert(3, 0);
                vert[0] = indices_data[0] + vid_base;
                vert[1] = indices_data[1] + vid_base;
                vert[2] = indices_data[2] + vid_base;
                // add face
                desc->addFace(vert, vertex_attr, mesh_group_name);
                indices_data += stride;
            } else {
                cout << "not scalar" << endl;
            }
        }
    } else {
        cout << "unsupported type" << endl;
    }
}

void GLTFSceneAdaptor::fillTexCoordData(const vector<int> &tex_indices,
                                        std::unordered_map<VertexId, VertexAttr> &vertex_attr, VertexId vid_base) {
    for (i32 slot_id = 0; slot_id < tex_indices.size(); ++slot_id) {
        i32 tex_idx = tex_indices[slot_id];
        int tex_buffer_view = data_.gltfAccessor[tex_idx].bufferView;
        int tex_buffer = data_.gltfBufferView[tex_buffer_view].buffer;
        int tex_byte_stride = data_.gltfBufferView[tex_buffer_view].byteStride;
        size_t tex_offset = data_.gltfAccessor[tex_idx].byteOffset + data_.gltfBufferView[tex_buffer_view].byteOffset;
        assert(data_.gltfAccessor[tex_idx].componentType == FLOAT);
        const float *tex_data = reinterpret_cast<const float *>(data_.gltfBufferData[tex_buffer].data() + tex_offset);
        int vert_idx = 0;
        int stride = 2;
        if (tex_byte_stride != -1) {
            stride = tex_byte_stride / sizeof(float);
        }
        for (int l = 0; l < data_.gltfAccessor[tex_idx].count; ++l) {
            if (data_.gltfAccessor[tex_idx].type == VEC2) {
                Vector2f tex(tex_data[0], tex_data[1]);
                vertex_attr[vid_base + vert_idx].setAttr<f32>(VertexAttrTag(VertexAttrTag::UV2, slot_id), tex);
                tex_data += stride;
            } else {
                VERNON_PANIC("Expect UV is vec2");
            }
            ++vert_idx;
        }
    }
}

void GLTFSceneAdaptor::fillNormalData(int norm_idx, std::unordered_map<VertexId, VertexAttr> &vertex_attr,
                                      VertexId vid_base) {
    if (norm_idx == -1)
        return;
    int norm_buffer_view = data_.gltfAccessor[norm_idx].bufferView;
    int norm_buffer = data_.gltfBufferView[norm_buffer_view].buffer;
    int norm_byte_stride = data_.gltfBufferView[norm_buffer_view].byteStride;
    size_t norm_offset = data_.gltfAccessor[norm_idx].byteOffset + data_.gltfBufferView[norm_buffer_view].byteOffset;
    assert(data_.gltfAccessor[norm_idx].componentType == FLOAT);
    const float *norm_data = reinterpret_cast<const float *>(data_.gltfBufferData[norm_buffer].data() + norm_offset);
    int vert_idx = 0;
    int stride = 3;
    if (norm_byte_stride != -1) {
        stride = norm_byte_stride / sizeof(float);
    }
    for (int l = 0; l < data_.gltfAccessor[norm_idx].count; ++l) {
        if (data_.gltfAccessor[norm_idx].type == VEC3) {
            vertex_attr[vid_base + vert_idx].setAttr<f32>(VertexAttrTag(VertexAttrTag::Normal),
                                                          Vector3f(norm_data[0], norm_data[1], norm_data[2]));
            norm_data += stride;
        } else {
            VERNON_PANIC("Expect normal is vec2");
        }
        ++vert_idx;
    }
}

void GLTFSceneAdaptor::fillJointData(const vector<int> &joint_indices, int skin_idx,
                                     std::unordered_map<VertexId, VertexAttr> &vertex_attr, VertexId vid_base) {
    for (i32 slot_id = 0; slot_id < joint_indices.size(); ++slot_id) {
        i32 joint_idx = joint_indices[slot_id];
        int joint_buffer_view = data_.gltfAccessor[joint_idx].bufferView;
        int joint_buffer = data_.gltfBufferView[joint_buffer_view].buffer;
        int joint_byte_stride = data_.gltfBufferView[joint_buffer_view].byteStride;
        size_t joint_offset =
            data_.gltfAccessor[joint_idx].byteOffset + data_.gltfBufferView[joint_buffer_view].byteOffset;
        if (data_.gltfAccessor[joint_idx].componentType == UNSIGNED_SHORT) {
            const unsigned short *joint_data =
                reinterpret_cast<const unsigned short *>(data_.gltfBufferData[joint_buffer].data() + joint_offset);
            int vert_idx = 0;
            for (int l = 0; l < data_.gltfAccessor[joint_idx].count; ++l) {
                // vector<int> joint;
                Eigen::Vector4i joint(-1, -1, -1, -1);
                int stride = 0;
                if (data_.gltfAccessor[joint_idx].type == SCALAR) {
                    joint(0) = joint_data[0];
                    stride = 1;
                } else if (data_.gltfAccessor[joint_idx].type == VEC2) {
                    joint(0) = joint_data[0];
                    joint(1) = joint_data[1];
                    stride = 2;
                } else if (data_.gltfAccessor[joint_idx].type == VEC3) {
                    joint(0) = joint_data[0];
                    joint(1) = joint_data[1];
                    joint(2) = joint_data[2];
                    stride = 3;
                } else if (data_.gltfAccessor[joint_idx].type == VEC4) {
                    joint(0) = joint_data[0];
                    joint(1) = joint_data[1];
                    joint(2) = joint_data[2];
                    joint(3) = joint_data[3];
                    stride = 4;
                } else {
                    cout << "unexpcted type" << endl;
                }
                if (joint_byte_stride != -1)
                    stride = joint_byte_stride / sizeof(unsigned short);
                // cout<<"type="<<data_.gltfAccessor[joint_idx].type<<",stride="<<stride<<endl;
                joint_data += stride;
                // cout<<"gltf vert="<<vert_idx<<endl;
                vertex_attr[vid_base + vert_idx].setAttr<i32>(VertexAttrTag(VertexAttrTag::JointIndex, slot_id), joint);
                ++vert_idx;
            }
        } else {
            cout << "joint type=" << data_.gltfAccessor[joint_idx].componentType << endl;
        }
    }
}

void GLTFSceneAdaptor::fillWeightData(const vector<int> &weight_indices,
                                      std::unordered_map<VertexId, VertexAttr> &vertex_attr, VertexId vid_base) {
    for (i32 slot_id = 0; slot_id < weight_indices.size(); ++slot_id) {
        i32 weight_idx = weight_indices[slot_id];
        int weight_buffer_view = data_.gltfAccessor[weight_idx].bufferView;
        int weight_buffer = data_.gltfBufferView[weight_buffer_view].buffer;
        int weight_stride = data_.gltfBufferView[weight_buffer_view].byteStride;
        size_t weight_offset =
            data_.gltfAccessor[weight_idx].byteOffset + data_.gltfBufferView[weight_buffer_view].byteOffset;
        if (data_.gltfAccessor[weight_idx].componentType == FLOAT) {
            const float *weight_data =
                reinterpret_cast<const float *>(data_.gltfBufferData[weight_buffer].data() + weight_offset);
            int vert_idx = 0;
            for (int l = 0; l < data_.gltfAccessor[weight_idx].count; ++l) {
                // vector<float> weights;
                Eigen::Vector4f weights(0, 0, 0, 0);
                int stride = 0;
                if (data_.gltfAccessor[weight_idx].type == SCALAR) {
                    weights(0) = weight_data[0];
                    stride = 1;
                } else if (data_.gltfAccessor[weight_idx].type == VEC2) {
                    weights(0) = weight_data[0];
                    weights(1) = weight_data[1];
                    stride = 2;
                } else if (data_.gltfAccessor[weight_idx].type == VEC3) {
                    weights(0) = weight_data[0];
                    weights(1) = weight_data[1];
                    weights(2) = weight_data[2];
                    stride = 3;
                } else if (data_.gltfAccessor[weight_idx].type == VEC4) {
                    weights(0) = weight_data[0];
                    weights(1) = weight_data[1];
                    weights(2) = weight_data[2];
                    weights(3) = weight_data[3];
                    stride = 4;
                } else {
                    cout << "unexpcted type" << endl;
                }
                if (weight_stride != -1)
                    stride = weight_stride / sizeof(float);
                weight_data += stride;
                vertex_attr[vid_base + vert_idx].setAttr<f32>(VertexAttrTag(VertexAttrTag::JointWeight, slot_id),
                                                              weights);
                ++vert_idx;
            }
        } else {
            cout << "weight type=" << data_.gltfAccessor[weight_idx].componentType << endl;
        }
    }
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

void GLTFSceneAdaptor::recursiveNodeHandle(int node_id, Object *parent) {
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

    if (node.skin != -1) {
        // fill skin data
        fillSkinInvBindMatrices(node.skin);
        // mesh must be defined if skin exists
        skin_map[node_id] = node.skin;
    }

    DeformableMeshComponent *mesh_comp = nullptr;
    if (node.mesh_index != -1) {
        int mesh_idx = node.mesh_index;
        int skin_idx = node.skin;
        // add mesh
        auto mesh = std::make_shared<DeformableMesh>();
        mesh_comp = obj->addGeometryComponent<DeformableMeshComponent>(data_.gltfMesh[mesh_idx].name);
        VertexId vid_base = 0;

        for (size_t k = 0; k < data_.gltfMesh[mesh_idx].primitives.size(); ++k) {
            int pos_idx = data_.gltfMesh[mesh_idx].primitives[k].attributes.POSITION;
            int norm_idx = data_.gltfMesh[mesh_idx].primitives[k].attributes.NORMAL;

            int indices_idx = data_.gltfMesh[mesh_idx].primitives[k].indices;
            int material_idx = data_.gltfMesh[mesh_idx].primitives[k].material;

            std::string mesh_group_name = "MeshGroup" + std::to_string(k);
            std::unordered_map<VertexId, VertexAttr> vertex_attrs;
            int vertex_num = fillPositionData(pos_idx, vertex_attrs, vid_base);
            fillTexCoordData(data_.gltfMesh[mesh_idx].primitives[k].attributes.TEXCOORD, vertex_attrs, vid_base);
            fillNormalData(norm_idx, vertex_attrs, vid_base);
            fillJointData(data_.gltfMesh[mesh_idx].primitives[k].attributes.JOINTS, skin_idx, vertex_attrs, vid_base);
            fillWeightData(data_.gltfMesh[mesh_idx].primitives[k].attributes.WEIGHTS, vertex_attrs, vid_base);

            // face index fill
            cout << "face data"
                 << ", index=" << indices_idx << endl;
            fillFaceIndex(indices_idx, mesh.get(), vertex_attrs, vid_base, mesh_group_name);
            // update next mesh group base vid
            vid_base += vertex_num;

            // material data fill
            cout << "material data" << endl;
            if (material_idx != -1) {
                int norm_tex_id = data_.gltfMaterial[material_idx].normalTexture.index;
                int base_color_id = data_.gltfMaterial[material_idx].pbrMetallicRoughness.baseColorTexture.index;
                int metallic_roughness_id =
                    data_.gltfMaterial[material_idx].pbrMetallicRoughness.metallicRoughnessTexture.index;
                int emissive_tex_id = data_.gltfMaterial[material_idx].emissiveTexture.index;
                int occlusion_tex_id = data_.gltfMaterial[material_idx].occlusionTexture.index;
                auto pbr = utils::makeCopyOnWrite<render::PBRMaterial>(
                    data_.gltfMaterial[material_idx].pbrMetallicRoughness.roughnessFactor,
                    data_.gltfMaterial[material_idx].pbrMetallicRoughness.metallicFactor);
                auto *pbr_material = pbr.sharedWrite();
                pbr_material->setName(data_.gltfMaterial[material_idx].name);
                pbr_material->setBaseColorFactor(data_.gltfMaterial[material_idx].pbrMetallicRoughness.baseColorFactor);
                pbr_material->setEmissiveFactor(data_.gltfMaterial[material_idx].emissiveFactor);
                pbr_material->setDoubleSided(data_.gltfMaterial[material_idx].doubleSided);
                if (data_.gltfMaterial[material_idx].alphaMode == BLEND_MODE) {
                    pbr_material->setRenderQueue(render::RenderQueue::Transparent);
                } else if (data_.gltfMaterial[material_idx].alphaMode == MASK_MODE) {
                    pbr_material->setAlphaCutoff(data_.gltfMaterial[material_idx].alphaCutoff);
                }

                if (norm_tex_id != -1) {
                    int normSampler = data_.gltfTexture[norm_tex_id].sampler;

                    int source = data_.gltfTexture[norm_tex_id].source;
                    int image_buffer_view = data_.gltfImage[source].bufferView;
                    render::Texture2D normal_map;
                    if (image_buffer_view != -1) {
                        int image_buffer = data_.gltfBufferView[image_buffer_view].buffer;
                        size_t image_bytes = data_.gltfBufferView[image_buffer_view].byteLength;
                        size_t image_offset = data_.gltfBufferView[image_buffer_view].byteOffset;
                        const uint8_t *image_data =
                            reinterpret_cast<const uint8_t *>(data_.gltfBufferData[image_buffer].data() + image_offset);
                        normal_map.createTexture(image_data, image_bytes, data_.gltfSampler[normSampler].texParams);
                        pbr_material->setNormalMap(normal_map);
                    } else if (data_.gltfImage[source].uri.size()) {
                        normal_map.createTexture(data_.gltfImage[source].uri, data_.gltfSampler[normSampler].texParams);
                        pbr_material->setNormalMap(normal_map);
                    }
                }
                if (base_color_id != -1) {
                    render::Texture2D albedo_map;
                    int albedo_sampler = data_.gltfTexture[base_color_id].sampler;

                    int source = data_.gltfTexture[base_color_id].source;
                    int image_buffer_view = data_.gltfImage[source].bufferView;
                    if (image_buffer_view != -1) {
                        int image_buffer = data_.gltfBufferView[image_buffer_view].buffer;
                        size_t image_bytes = data_.gltfBufferView[image_buffer_view].byteLength;
                        size_t image_offset = data_.gltfBufferView[image_buffer_view].byteOffset;
                        const uint8_t *image_data =
                            reinterpret_cast<const uint8_t *>(data_.gltfBufferData[image_buffer].data() + image_offset);
                        albedo_map.createTexture(image_data, image_bytes, data_.gltfSampler[albedo_sampler].texParams);
                        pbr_material->setAlbedoMap(albedo_map);
                    } else if (data_.gltfImage[source].uri.size()) {
                        albedo_map.createTexture(data_.gltfImage[source].uri,
                                                 data_.gltfSampler[albedo_sampler].texParams);
                        pbr_material->setAlbedoMap(albedo_map);
                    }
                }
                if (metallic_roughness_id != -1) {
                    render::Texture2D metallic_roughness_map;
                    int metallic_roughness_sampler = data_.gltfTexture[metallic_roughness_id].sampler;

                    int source = data_.gltfTexture[metallic_roughness_id].source;
                    int image_buffer_view = data_.gltfImage[source].bufferView;
                    if (image_buffer_view != -1) {
                        int image_buffer = data_.gltfBufferView[image_buffer_view].buffer;
                        size_t image_bytes = data_.gltfBufferView[image_buffer_view].byteLength;
                        size_t image_offset = data_.gltfBufferView[image_buffer_view].byteOffset;
                        const uint8_t *image_data =
                            reinterpret_cast<const uint8_t *>(data_.gltfBufferData[image_buffer].data() + image_offset);
                        metallic_roughness_map.createTexture(image_data, image_bytes,
                                                             data_.gltfSampler[metallic_roughness_sampler].texParams);
                        pbr_material->setRoughnessMetallic(metallic_roughness_map);
                    } else if (data_.gltfImage[source].uri.size()) {
                        metallic_roughness_map.createTexture(data_.gltfImage[source].uri,
                                                             data_.gltfSampler[metallic_roughness_sampler].texParams);
                        pbr_material->setRoughnessMetallic(metallic_roughness_map);
                    }
                }
                if (emissive_tex_id != -1) {
                    int emissiveSampler = data_.gltfTexture[emissive_tex_id].sampler;
                    render::Texture2D emissive_map;
                    int source = data_.gltfTexture[emissive_tex_id].source;
                    int image_buffer_view = data_.gltfImage[source].bufferView;
                    if (image_buffer_view != -1) {
                        int image_buffer = data_.gltfBufferView[image_buffer_view].buffer;
                        size_t image_bytes = data_.gltfBufferView[image_buffer_view].byteLength;
                        size_t image_offset = data_.gltfBufferView[image_buffer_view].byteOffset;
                        const uint8_t *image_data =
                            reinterpret_cast<const uint8_t *>(data_.gltfBufferData[image_buffer].data() + image_offset);
                        emissive_map.createTexture(image_data, image_bytes,
                                                   data_.gltfSampler[emissiveSampler].texParams);
                        pbr_material->setEmissiveMap(emissive_map);
                    } else if (data_.gltfImage[source].uri.size()) {
                        emissive_map.createTexture(data_.gltfImage[source].uri,
                                                   data_.gltfSampler[emissiveSampler].texParams);
                        pbr_material->setEmissiveMap(emissive_map);
                    }
                }
                if (occlusion_tex_id != -1) {
                    render::Texture2D occlusion_map;
                    pbr_material->setStrength(data_.gltfMaterial[material_idx].occlusionTexture.strength);
                    int occlusionSampler = data_.gltfTexture[occlusion_tex_id].sampler;

                    int source = data_.gltfTexture[occlusion_tex_id].source;
                    int image_buffer_view = data_.gltfImage[source].bufferView;
                    if (image_buffer_view != -1) {
                        int image_buffer = data_.gltfBufferView[image_buffer_view].buffer;
                        size_t image_bytes = data_.gltfBufferView[image_buffer_view].byteLength;
                        size_t image_offset = data_.gltfBufferView[image_buffer_view].byteOffset;
                        const uint8_t *image_data =
                            reinterpret_cast<const uint8_t *>(data_.gltfBufferData[image_buffer].data() + image_offset);
                        occlusion_map.createTexture(image_data, image_bytes,
                                                    data_.gltfSampler[occlusionSampler].texParams);
                        pbr_material->setOcclusionMap(occlusion_map);
                    } else if (data_.gltfImage[source].uri.size()) {
                        occlusion_map.createTexture(data_.gltfImage[source].uri,
                                                    data_.gltfSampler[occlusionSampler].texParams);
                        pbr_material->setOcclusionMap(occlusion_map);
                    }
                }
                const auto &cc = data_.gltfMaterial[material_idx].clearcoat;
                if (cc.clearcoatFactor > 0.0f) {
                    pbr_material->setClearcoatFactor(cc.clearcoatFactor);
                    pbr_material->setClearcoatRoughness(cc.clearcoatRoughnessFactor);
                    if (cc.clearcoatTexture.index != -1) {
                        int tex_id = cc.clearcoatTexture.index;
                        int sampler_id = data_.gltfTexture[tex_id].sampler;
                        int source = data_.gltfTexture[tex_id].source;
                        int image_buffer_view = data_.gltfImage[source].bufferView;
                        render::Texture2D cc_map;
                        if (image_buffer_view != -1) {
                            int image_buffer = data_.gltfBufferView[image_buffer_view].buffer;
                            size_t image_bytes = data_.gltfBufferView[image_buffer_view].byteLength;
                            size_t image_offset = data_.gltfBufferView[image_buffer_view].byteOffset;
                            const uint8_t *image_data = reinterpret_cast<const uint8_t *>(
                                data_.gltfBufferData[image_buffer].data() + image_offset);
                            cc_map.createTexture(image_data, image_bytes, data_.gltfSampler[sampler_id].texParams);
                        } else if (data_.gltfImage[source].uri.size()) {
                            cc_map.createTexture(data_.gltfImage[source].uri, data_.gltfSampler[sampler_id].texParams);
                        }
                        pbr_material->setClearcoatMap(cc_map);
                    }
                    if (cc.clearcoatNormalTexture.index != -1) {
                        int tex_id = cc.clearcoatNormalTexture.index;
                        int sampler_id = data_.gltfTexture[tex_id].sampler;
                        int source = data_.gltfTexture[tex_id].source;
                        int image_buffer_view = data_.gltfImage[source].bufferView;
                        render::Texture2D cc_normal;
                        if (image_buffer_view != -1) {
                            int image_buffer = data_.gltfBufferView[image_buffer_view].buffer;
                            size_t image_bytes = data_.gltfBufferView[image_buffer_view].byteLength;
                            size_t image_offset = data_.gltfBufferView[image_buffer_view].byteOffset;
                            const uint8_t *image_data = reinterpret_cast<const uint8_t *>(
                                data_.gltfBufferData[image_buffer].data() + image_offset);
                            cc_normal.createTexture(image_data, image_bytes, data_.gltfSampler[sampler_id].texParams);
                        } else if (data_.gltfImage[source].uri.size()) {
                            cc_normal.createTexture(data_.gltfImage[source].uri,
                                                    data_.gltfSampler[sampler_id].texParams);
                        }
                        pbr_material->setClearcoatNormalMap(cc_normal);
                    }
                }
                const auto &tr = data_.gltfMaterial[material_idx].transmission;
                if (tr.transmissionFactor > 0.0f) {
                    pbr_material->setTransmissionFactor(tr.transmissionFactor);
                    pbr_material->setRenderQueue(render::RenderQueue::Transparent);
                    if (tr.transmissionTexture.index != -1) {
                        int tex_id = tr.transmissionTexture.index;
                        int sampler_id = data_.gltfTexture[tex_id].sampler;
                        int source = data_.gltfTexture[tex_id].source;
                        int image_buffer_view = data_.gltfImage[source].bufferView;
                        render::Texture2D tr_map;
                        if (image_buffer_view != -1) {
                            int image_buffer = data_.gltfBufferView[image_buffer_view].buffer;
                            size_t image_bytes = data_.gltfBufferView[image_buffer_view].byteLength;
                            size_t image_offset = data_.gltfBufferView[image_buffer_view].byteOffset;
                            const uint8_t *image_data = reinterpret_cast<const uint8_t *>(
                                data_.gltfBufferData[image_buffer].data() + image_offset);
                            tr_map.createTexture(image_data, image_bytes, data_.gltfSampler[sampler_id].texParams);
                        } else if (data_.gltfImage[source].uri.size()) {
                            tr_map.createTexture(data_.gltfImage[source].uri, data_.gltfSampler[sampler_id].texParams);
                        }
                        pbr_material->setTransmissionMap(tr_map);
                    }
                }
                mesh_comp->setMaterial(pbr, mesh_group_name);
            } else {
                // assign default material
                auto pbr = utils::makeCopyOnWrite<render::PBRMaterial>();
                mesh_comp->setMaterial(pbr, mesh_group_name);
            }
        }
        // commit change
        mesh->commitDescriptor();
        // bake mesh
        mesh->build();
        // set mesh to component
        mesh_comp->setMesh(mesh);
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
        recursiveNodeHandle(child_id, obj.get());
    }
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

void GLTFSceneAdaptor::buildSkinComponent(int skin_idx, DeformableMeshComponent *mesh) {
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

AssetsData GLTFSceneAdaptor::buildAssetsData() {
    AssetsData assets_data;

    // Process scenes: create Objects and attach per-skin SkinComponents
    for (size_t i = 0; i < data_.gltfScene.size(); ++i) {
        for (size_t j = 0; j < data_.gltfScene[i].nodes_index.size(); ++j) {
            int node_idx = data_.gltfScene[i].nodes_index[j];
            recursiveNodeHandle(node_idx);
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
    // add Object to scene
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
    return assets_data;
}

void GLTFSceneAdaptor::addToScene(Scene *scene, SkinAnimationSystem *anim_sys) {

    // Process scenes: create Objects and attach per-skin SkinComponents
    for (size_t i = 0; i < data_.gltfScene.size(); ++i) {
        for (size_t j = 0; j < data_.gltfScene[i].nodes_index.size(); ++j) {
            int node_idx = data_.gltfScene[i].nodes_index[j];
            recursiveNodeHandle(node_idx);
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
    // add Object to scene
    for (auto &[node_id, node] : node_map) {
        scene->addObject(node.first);
    }
    if (!skeletons.empty()) {

        if (anim_sys != nullptr) {
            anim_sys->setSkeleton(skeletons);
        }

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
        if (anim_sys != nullptr && !anim_clips.empty()) {
            anim_sys->setAnimationClips(std::move(anim_clips));
        }
    }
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
