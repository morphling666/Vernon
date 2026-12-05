#include "gltf.h"
#include "utils/base64.h"
#include "utils/format.hpp"

using namespace std;
using namespace Eigen;

namespace vernon {
namespace {

template <typename Enum, usize Size>
Option<Enum> gltfSamplerValue(int value, const std::array<std::pair<int, Enum>, Size> &values) {
    for (const auto &[gltf_value, result] : values) {
        if (value == gltf_value) {
            return result;
        }
    }
    return none;
}

struct GltfMinFilter {
    render::SamplerFilter filter;
    render::SamplerMipmapMode mipmap_mode;
};

Option<GltfMinFilter> gltfMinFilter(int value) {
    constexpr std::array values = {
        std::pair{9728, GltfMinFilter{render::SamplerFilter::Nearest, render::SamplerMipmapMode::Nearest}},
        std::pair{9729, GltfMinFilter{render::SamplerFilter::Linear, render::SamplerMipmapMode::Nearest}},
        std::pair{9984, GltfMinFilter{render::SamplerFilter::Nearest, render::SamplerMipmapMode::Nearest}},
        std::pair{9985, GltfMinFilter{render::SamplerFilter::Linear, render::SamplerMipmapMode::Nearest}},
        std::pair{9986, GltfMinFilter{render::SamplerFilter::Nearest, render::SamplerMipmapMode::Linear}},
        std::pair{9987, GltfMinFilter{render::SamplerFilter::Linear, render::SamplerMipmapMode::Linear}},
    };
    return gltfSamplerValue(value, values);
}

Option<render::SamplerFilter> gltfMagFilter(int value) {
    constexpr std::array values = {
        std::pair{9728, render::SamplerFilter::Nearest},
        std::pair{9729, render::SamplerFilter::Linear},
    };
    return gltfSamplerValue(value, values);
}

Option<render::SamplerAddressMode> gltfAddressMode(int value) {
    constexpr std::array values = {
        std::pair{33071, render::SamplerAddressMode::ClampToEdge},
        std::pair{33648, render::SamplerAddressMode::MirroredRepeat},
        std::pair{10497, render::SamplerAddressMode::Repeat},
    };
    return gltfSamplerValue(value, values);
}

} // namespace

constexpr int max_attr_num = 4;

void GLTFParser::parseBinaryFormat(const std::filesystem::path &filename, fstream &gltf) {
    size_t chunk_bytes = data_.header.length - sizeof(GLTFHeader);
    size_t chunk_pos = 0;
    while (chunk_pos < chunk_bytes) {
        uint32_t chunk_header[2];
        gltf.read((char *)chunk_header, sizeof(chunk_header));
        chunk_pos += sizeof(chunk_header);
        size_t chunkLength = chunk_header[0];
        vector<u8> content(chunkLength);
        gltf.read(reinterpret_cast<char *>(content.data()), chunkLength);
        if (chunk_header[1] == GLTF_CHUNK_JSON_TYPE) {
            nlohmann::json root = nlohmann::json::parse(content.data(), content.data() + chunkLength);
            parseJson(filename, root);
        } else if (chunk_header[1] == GLTF_CHUNK_BIN_TYPE) {
            data_.gltfBufferData[0] = std::move(content);
        }
        chunk_pos += chunkLength;
    }
    gltf.close();
}

void GLTFParser::parseJson(const std::filesystem::path &filename, const nlohmann::json &root) {
    const nlohmann::json &asset = root["asset"];
    const nlohmann::json &scene = root["scene"];
    const nlohmann::json &scenes = root["scenes"];
    const nlohmann::json &nodes = root["nodes"];
    const nlohmann::json &meshes = root["meshes"];
    const nlohmann::json &accessors = root["accessors"];
    const nlohmann::json &bufferViews = root["bufferViews"];
    const nlohmann::json &buffers = root["buffers"];

    if (asset.contains("generator")) {
        data_.generator = asset["generator"];
    }
    if (asset.contains("version")) {
        data_.version = asset["version"];
    }
    int scene_index = scene.get<int>();
    // cout << scene_index << endl;
    int scenes_size = scenes.size();
    for (int i = 0; i < scenes_size; ++i) {
        GLTFScene gs;
        if (scenes[i].contains("name")) {
            gs.name = scenes[i]["name"];
        }
        if (scenes[i].contains("nodes")) {
            const nlohmann::json &nodes_vec = scenes[i]["nodes"];
            int nodes_size = nodes_vec.size();
            for (int j = 0; j < nodes_size; ++j) {
                gs.nodes_index.emplace_back(nodes_vec[j].get<int>());
            }
        }
        data_.gltfScene.emplace_back(gs);
    }
    cout << "node begin " << endl;
    int nodes_size = nodes.size();
    for (int i = 0; i < nodes_size; ++i) {
        GLTFNode gn;
        if (nodes[i].contains("mesh")) {
            gn.mesh_index = nodes[i]["mesh"];
        }
        if (nodes[i].contains("camera")) {
            gn.camera = nodes[i]["camera"];
        }
        if (nodes[i].contains("name")) {
            gn.name = nodes[i]["name"];
        }
        if (nodes[i].contains("rotation")) {
            const nlohmann::json &rotation_vec = nodes[i]["rotation"];
            Quaterniond rotate;
            rotate.x() = rotation_vec[0];
            rotate.y() = rotation_vec[1];
            rotate.z() = rotation_vec[2];
            rotate.w() = rotation_vec[3];
            gn.rotation = rotate;
        }
        if (nodes[i].contains("scale")) {
            const nlohmann::json &scale_vec = nodes[i]["scale"];
            Vector3d scale;
            scale.x() = scale_vec[0];
            scale.y() = scale_vec[1];
            scale.z() = scale_vec[2];
            gn.scale = scale;
        }
        if (nodes[i].contains("translation")) {
            const nlohmann::json &translation_vec = nodes[i]["translation"];
            Vector3d trans;
            trans.x() = translation_vec[0];
            trans.y() = translation_vec[1];
            trans.z() = translation_vec[2];
            gn.translation = trans;
        }
        if (nodes[i].contains("matrix")) {
            const nlohmann::json &matrix_val = nodes[i]["matrix"];
            for (int j = 0; j < 4; ++j) {
                for (int k = 0; k < 4; ++k) {
                    gn.transform(k, j) = matrix_val[j * 4 + k];
                }
            }
            gn.kind = GLTFTransformKind::Matrix;
        }
        if (nodes[i].contains("weights")) {
            const nlohmann::json &weights_val = nodes[i]["weights"];
            usize weights_size = weights_val.size();
            gn.weights = Eigen::VectorXd::Zero(weights_size);
            for (usize i = 0; i < weights_size; ++i) {
                gn.weights(i) = weights_val[i];
            }
        }
        if (nodes[i].contains("skin")) {
            gn.skin = nodes[i]["skin"];
        }
        if (nodes[i].contains("children")) {
            const nlohmann::json &children_nodes = nodes[i]["children"];
            int nodes_size = children_nodes.size();
            for (int j = 0; j < nodes_size; ++j) {
                int node_id = children_nodes[j];
                gn.children.emplace_back(node_id);
            }
        }
        data_.gltfNode.emplace_back(gn);
    }
    cout << "material begin" << endl;
    if (root.contains("materials")) {
        const nlohmann::json &materials = root["materials"];
        int materials_size = materials.size();
        for (int i = 0; i < materials_size; ++i) {
            GLTFMaterial gm;
            if (materials[i].contains("doubleSided")) {
                gm.doubleSided = materials[i]["doubleSided"].get<bool>();
            }
            if (materials[i].contains("name")) {
                gm.name = materials[i]["name"];
            }
            if (materials[i].contains("normalTexture")) {
                const nlohmann::json &norm_tex = materials[i]["normalTexture"];
                if (norm_tex.contains("index"))
                    gm.normalTexture.index = norm_tex["index"];
                if (norm_tex.contains("texCoord"))
                    gm.normalTexture.texCoord = norm_tex["texCoord"];
                if (norm_tex.contains("scale"))
                    gm.normalTexture.scale = norm_tex["scale"];
            }
            if (materials[i].contains("pbrMetallicRoughness")) {
                const nlohmann::json &pbr_rough = materials[i]["pbrMetallicRoughness"];
                if (pbr_rough.contains("baseColorTexture")) {
                    const nlohmann::json &base_color_tex = pbr_rough["baseColorTexture"];
                    if (base_color_tex.contains("index"))
                        gm.pbrMetallicRoughness.baseColorTexture.index = base_color_tex["index"];
                    if (base_color_tex.contains("texCoord"))
                        gm.pbrMetallicRoughness.baseColorTexture.texCoord = base_color_tex["texCoord"];
                }
                if (pbr_rough.contains("baseColorFactor")) {
                    const nlohmann::json &base_color_factor = pbr_rough["baseColorFactor"];
                    gm.pbrMetallicRoughness.baseColorFactor.x() = base_color_factor[0];
                    gm.pbrMetallicRoughness.baseColorFactor.y() = base_color_factor[1];
                    gm.pbrMetallicRoughness.baseColorFactor.z() = base_color_factor[2];
                    gm.pbrMetallicRoughness.baseColorFactor.w() = base_color_factor[3];
                }
                if (pbr_rough.contains("metallicFactor")) {
                    gm.pbrMetallicRoughness.metallicFactor = pbr_rough["metallicFactor"];
                }
                if (pbr_rough.contains("roughnessFactor")) {
                    gm.pbrMetallicRoughness.roughnessFactor = pbr_rough["roughnessFactor"];
                }
                if (pbr_rough.contains("metallicRoughnessTexture")) {
                    const nlohmann::json &mr_tex = pbr_rough["metallicRoughnessTexture"];
                    if (mr_tex.contains("index"))
                        gm.pbrMetallicRoughness.metallicRoughnessTexture.index = mr_tex["index"];
                    if (mr_tex.contains("texCoord"))
                        gm.pbrMetallicRoughness.metallicRoughnessTexture.texCoord = mr_tex["texCoord"];
                }
            }
            if (materials[i].contains("occlusionTexture")) {
                const nlohmann::json &occ_tex = materials[i]["occlusionTexture"];
                if (occ_tex.contains("index"))
                    gm.occlusionTexture.index = occ_tex["index"];
                if (occ_tex.contains("texCoord"))
                    gm.occlusionTexture.texCoord = occ_tex["texCoord"];
                if (occ_tex.contains("strength"))
                    gm.occlusionTexture.strength = occ_tex["strength"];
            }
            if (materials[i].contains("emissiveTexture")) {
                const nlohmann::json &em_tex = materials[i]["emissiveTexture"];
                if (em_tex.contains("index"))
                    gm.emissiveTexture.index = em_tex["index"];
                if (em_tex.contains("texCoord"))
                    gm.emissiveTexture.texCoord = em_tex["texCoord"];
            }
            if (materials[i].contains("emissiveFactor")) {
                const nlohmann::json &em_factor = materials[i]["emissiveFactor"];
                gm.emissiveFactor.x() = em_factor[0];
                gm.emissiveFactor.y() = em_factor[1];
                gm.emissiveFactor.z() = em_factor[2];
            }
            if (materials[i].contains("alphaMode")) {
                std::string mode = materials[i]["alphaMode"];
                if (mode == "OPAQUE")
                    gm.alphaMode = OPAQUE_MODE;
                else if (mode == "MASK")
                    gm.alphaMode = MASK_MODE;
                else if (mode == "BLEND")
                    gm.alphaMode = BLEND_MODE;
            }
            if (materials[i].contains("alphaCutoff"))
                gm.alphaCutoff = materials[i]["alphaCutoff"];
            if (materials[i].contains("extras") && materials[i]["extras"].is_object() &&
                materials[i]["extras"].contains("vernon_material") &&
                materials[i]["extras"]["vernon_material"].is_string())
                gm.vernonMaterial = materials[i]["extras"]["vernon_material"];
            if (materials[i].contains("extensions")) {
                const nlohmann::json &exts = materials[i]["extensions"];
                if (exts.contains("KHR_materials_clearcoat")) {
                    const nlohmann::json &cc = exts["KHR_materials_clearcoat"];
                    if (cc.contains("clearcoatFactor"))
                        gm.clearcoat.clearcoatFactor = cc["clearcoatFactor"];
                    if (cc.contains("clearcoatRoughnessFactor"))
                        gm.clearcoat.clearcoatRoughnessFactor = cc["clearcoatRoughnessFactor"];
                    if (cc.contains("clearcoatTexture")) {
                        if (cc["clearcoatTexture"].contains("index"))
                            gm.clearcoat.clearcoatTexture.index = cc["clearcoatTexture"]["index"];
                    }
                    if (cc.contains("clearcoatNormalTexture")) {
                        if (cc["clearcoatNormalTexture"].contains("index"))
                            gm.clearcoat.clearcoatNormalTexture.index = cc["clearcoatNormalTexture"]["index"];
                        if (cc["clearcoatNormalTexture"].contains("scale"))
                            gm.clearcoat.clearcoatNormalTexture.scale = cc["clearcoatNormalTexture"]["scale"];
                    }
                }
                if (exts.contains("KHR_materials_transmission")) {
                    const nlohmann::json &tr = exts["KHR_materials_transmission"];
                    if (tr.contains("transmissionFactor"))
                        gm.transmission.transmissionFactor = tr["transmissionFactor"];
                    if (tr.contains("transmissionTexture")) {
                        if (tr["transmissionTexture"].contains("index"))
                            gm.transmission.transmissionTexture.index = tr["transmissionTexture"]["index"];
                    }
                }
            }
            data_.gltfMaterial.emplace_back(gm);
        }
    }
    int meshes_size = meshes.size();
    cout << "mesh begin " << endl;
    for (int i = 0; i < meshes_size; ++i) {
        GLTFMesh gm;
        if (meshes[i].contains("name")) {
            gm.name = meshes[i]["name"];
        }
        if (meshes[i].contains("primitives")) {
            const nlohmann::json &primitive = meshes[i]["primitives"];
            int p_size = primitive.size();
            for (int j = 0; j < p_size; ++j) {
                GLTFPrimitive pri;
                if (primitive[j].contains("attributes")) {
                    const nlohmann::json &attr = primitive[j]["attributes"];
                    if (attr.contains("POSITION")) {
                        pri.attributes.POSITION = attr["POSITION"];
                    }
                    if (attr.contains("TANGENT")) {
                        pri.attributes.TANGENT = attr["TANGENT"];
                    }
                    if (attr.contains("NORMAL")) {
                        pri.attributes.NORMAL = attr["NORMAL"];
                    }
                    for (int j = 0; j < max_attr_num; ++j) {
                        string prefix = "TEXCOORD_";
                        string suffix = to_string(j);
                        string val_name = prefix + suffix;
                        if (attr.contains(val_name)) {
                            pri.attributes.TEXCOORD.emplace_back(attr[val_name].get<int>());
                        }
                        prefix = "COLOR_";
                        val_name = prefix + suffix;
                        if (attr.contains(val_name)) {
                            pri.attributes.COLOR.emplace_back(attr[val_name].get<int>());
                        }
                        prefix = "JOINTS_";
                        val_name = prefix + suffix;
                        if (attr.contains(val_name)) {
                            pri.attributes.JOINTS.emplace_back(attr[val_name].get<int>());
                        }
                        prefix = "WEIGHTS_";
                        val_name = prefix + suffix;
                        if (attr.contains(val_name)) {
                            pri.attributes.WEIGHTS.emplace_back(attr[val_name].get<int>());
                        }
                    }
                }
                if (primitive[j].contains("indices")) {
                    pri.indices = primitive[j]["indices"];
                }
                if (primitive[j].contains("material")) {
                    pri.material = primitive[j]["material"];
                }
                if (primitive[j].contains("mode")) {
                    pri.mode = primitive[j]["mode"];
                }
                gm.primitives.emplace_back(pri);
            }
        }
        if (meshes[i].contains("weights")) {
            const nlohmann::json &weights = meshes[i]["weights"];
            int weight_size = weights.size();
            for (int j = 0; j < weight_size; ++j) {
                gm.weights.emplace_back(weights[j].get<float>());
            }
        }
        data_.gltfMesh.emplace_back(gm);
    }
    // check textures exist
    if (root.contains("textures")) {
        const nlohmann::json &textures = root["textures"];
        u32 textures_size = textures.size();
        cout << "texture begin, size= " << textures_size << endl;
        for (u32 i = 0; i < textures_size; ++i) {
            GLTFTexture gt;
            if (textures[i].contains("sampler")) {
                gt.sampler = textures[i]["sampler"];
            }
            if (textures[i].contains("source")) {
                gt.source = textures[i]["source"];
            }
            data_.gltfTexture.emplace_back(gt);
        }
    }

    std::filesystem::path file_path;
    if (filename.has_parent_path()) {
        file_path = filename.parent_path();
    }
    if (root.contains("images")) {
        cout << "image begin" << endl;
        const nlohmann::json &images = root["images"];
        int images_size = images.size();
        for (int i = 0; i < images_size; ++i) {
            GLTFImage gi;
            if (images[i].contains("name")) {
                gi.name = images[i]["name"];
            }
            if (images[i].contains("bufferView")) {
                gi.bufferView = images[i]["bufferView"];
            }
            if (images[i].contains("mimeType")) {
                std::string mt = images[i]["mimeType"];
                if (mt == "image/png")
                    gi.mimeType = GLTFImageType::Png;
                else if (mt == "image/jpeg")
                    gi.mimeType = GLTFImageType::Jpeg;
            }
            if (images[i].contains("uri")) {
                std::string image_path = file_path.string() + "/" + images[i]["uri"].get<std::string>();
                gi.uri = image_path;
            }
            data_.gltfImage.emplace_back(gi);
        }
    }
    int accessors_size = accessors.size();
    cout << "accessor begin" << endl;
    for (int i = 0; i < accessors_size; ++i) {
        GLTFAccessor ga;
        if (accessors[i].contains("bufferView")) {
            ga.bufferView = accessors[i]["bufferView"];
        }
        if (accessors[i].contains("byteOffset")) {
            ga.byteOffset = accessors[i]["byteOffset"];
        }
        if (accessors[i].contains("componentType")) {
            int ct = accessors[i]["componentType"];
            if (ct == 5120)
                ga.componentType = BYTE;
            else if (ct == 5121)
                ga.componentType = UNSIGNED_BYTE;
            else if (ct == 5122)
                ga.componentType = SHORT;
            else if (ct == 5123)
                ga.componentType = UNSIGNED_SHORT;
            else if (ct == 5125)
                ga.componentType = UNSIGNED_INT;
            else if (ct == 5126)
                ga.componentType = FLOAT;
        }
        if (accessors[i].contains("count")) {
            ga.count = accessors[i]["count"];
        }
        if (accessors[i].contains("normalized")) {
            ga.normalized = accessors[i]["normalized"];
        }
        if (accessors[i].contains("type")) {
            std::string data_type = accessors[i]["type"];
            if (data_type == "SCALAR")
                ga.type = SCALAR;
            else if (data_type == "VEC2")
                ga.type = VEC2;
            else if (data_type == "VEC3")
                ga.type = VEC3;
            else if (data_type == "VEC4")
                ga.type = VEC4;
            else if (data_type == "MAT2")
                ga.type = MAT2;
            else if (data_type == "MAT3")
                ga.type = MAT3;
            else if (data_type == "MAT4")
                ga.type = MAT4;
        }
        if (accessors[i].contains("max")) {
            const nlohmann::json &max_val = accessors[i]["max"];
            int m = 0;
            int n = 0;
            if (ga.type == SCALAR) {
                m = n = 1;
            } else if (ga.type == VEC2) {
                m = 2;
            } else if (ga.type == VEC3) {
                m = 3;
                n = 1;
            } else if (ga.type == VEC4) {
                m = 4;
                n = 1;
            } else if (ga.type == MAT2) {
                m = n = 2;
            } else if (ga.type == MAT3) {
                m = n = 3;
            } else if (ga.type == MAT4) {
                m = n = 4;
            }
            MatrixXd max_vec(m, n);
            for (int row = 0; row < m; ++row) {
                for (int col = 0; col < n; ++col) {
                    int linear_index = n * row + col;
                    max_vec(row, col) = max_val[linear_index];
                }
            }
            ga.max_value = max_vec;
        }
        if (accessors[i].contains("min")) {
            const nlohmann::json &min_val = accessors[i]["min"];
            int m = 0;
            int n = 0;
            if (ga.type == SCALAR) {
                m = n = 1;
            } else if (ga.type == VEC2) {
                m = 2;
            } else if (ga.type == VEC3) {
                m = 3;
                n = 1;
            } else if (ga.type == VEC4) {
                m = 4;
                n = 1;
            } else if (ga.type == MAT2) {
                m = n = 2;
            } else if (ga.type == MAT3) {
                m = n = 3;
            } else if (ga.type == MAT4) {
                m = n = 4;
            }
            MatrixXd min_vec(m, n);
            for (int row = 0; row < m; ++row) {
                for (int col = 0; col < n; ++col) {
                    int linear_index = n * row + col;
                    min_vec(row, col) = min_val[linear_index];
                }
            }
            ga.min_value = min_vec;
        }
        data_.gltfAccessor.emplace_back(ga);
    }
    cout << "buffer view begin" << endl;
    int bufferViews_size = bufferViews.size();
    for (int i = 0; i < bufferViews_size; ++i) {
        GLTFBufferView gb;
        if (bufferViews[i].contains("buffer")) {
            gb.buffer = bufferViews[i]["buffer"];
        }
        if (bufferViews[i].contains("byteLength")) {
            gb.byteLength = bufferViews[i]["byteLength"];
        }
        if (bufferViews[i].contains("byteOffset")) {
            gb.byteOffset = bufferViews[i]["byteOffset"];
        }
        if (bufferViews[i].contains("byteStride")) {
            gb.byteStride = bufferViews[i]["byteStride"];
        }
        data_.gltfBufferView.emplace_back(gb);
    }
    if (root.contains("samplers")) {
        const nlohmann::json &samplers = root["samplers"];
        cout << "sample begin" << endl;
        int samplers_size = samplers.size();
        for (int i = 0; i < samplers_size; ++i) {
            GLTFSampler gs;
            if (samplers[i].contains("magFilter")) {
                auto filter = gltfMagFilter(samplers[i]["magFilter"]);
                if (filter) {
                    gs.descriptor.mag_filter = filter.value();
                }
            }
            if (samplers[i].contains("minFilter")) {
                auto filter = gltfMinFilter(samplers[i]["minFilter"]);
                if (filter) {
                    gs.descriptor.min_filter = filter.value().filter;
                    gs.descriptor.mipmap_mode = filter.value().mipmap_mode;
                }
            }
            if (samplers[i].contains("wrapS")) {
                auto mode = gltfAddressMode(samplers[i]["wrapS"]);
                if (mode) {
                    gs.descriptor.address_modes[0] = mode.value();
                }
            }
            if (samplers[i].contains("wrapT")) {
                auto mode = gltfAddressMode(samplers[i]["wrapT"]);
                if (mode) {
                    gs.descriptor.address_modes[1] = mode.value();
                }
            }
            data_.gltfSampler.emplace_back(gs);
        }
    }
    if (root.contains("skins")) {
        cout << "skin begin" << endl;
        const nlohmann::json &skins = root["skins"];
        int skins_size = skins.size();
        for (int i = 0; i < skins_size; ++i) {
            GLTFSkin gs;
            if (skins[i].contains("inverseBindMatrices")) {
                gs.inverseBindMatrices = skins[i]["inverseBindMatrices"];
            }
            if (skins[i].contains("skeleton")) {
                gs.skeleton = skins[i]["skeleton"];
            }
            if (skins[i].contains("joints")) {
                const nlohmann::json &joints = skins[i]["joints"];
                int joints_size = joints.size();
                for (int j = 0; j < joints_size; ++j) {
                    gs.joints.emplace_back(joints[j].get<int>());
                }
            }
            if (skins[i].contains("name")) {
                gs.name = skins[i]["name"];
            }
            data_.gltfSkin.emplace_back(gs);
        }
    }
    if (root.contains("animations")) {
        cout << "animation begin" << endl;
        const nlohmann::json &animations = root["animations"];
        int animations_size = animations.size();
        for (int i = 0; i < animations_size; ++i) {
            GLTFAnimation ga;
            if (animations[i].contains("channels")) {
                const nlohmann::json &channels = animations[i]["channels"];
                int channels_size = channels.size();

                for (int j = 0; j < channels_size; ++j) {
                    AnimationChannel ac;
                    if (channels[j].contains("sampler")) {
                        ac.sampler = channels[j]["sampler"];
                    }
                    if (channels[j].contains("target")) {
                        if (channels[j]["target"].contains("node")) {
                            ac.node = channels[j]["target"]["node"];
                        }
                        if (channels[j]["target"].contains("path")) {
                            ac.path = channels[j]["target"]["path"];
                        }
                    }
                    ga.channels.emplace_back(ac);
                }
            }
            if (animations[i].contains("samplers")) {
                const nlohmann::json &samplers = animations[i]["samplers"];
                int samplers_size = samplers.size();
                for (int j = 0; j < samplers_size; ++j) {
                    AnimationSampler as;
                    if (samplers[j].contains("input")) {
                        as.input = samplers[j]["input"];
                    }
                    if (samplers[j].contains("output")) {
                        as.output = samplers[j]["output"];
                    }
                    as.interpolation = InterpolationType::Linear;
                    if (samplers[j].contains("interpolation")) {
                        std::string interpolation = samplers[j]["interpolation"];
                        if (interpolation == "LINEAR")
                            as.interpolation = InterpolationType::Linear;
                        else if (interpolation == "CUBICSPLINE")
                            as.interpolation = InterpolationType::CubicSpline;
                        else if (interpolation == "STEP")
                            as.interpolation = InterpolationType::Step;
                    }
                    ga.samplers.emplace_back(as);
                }
            }
            if (animations[i].contains("name")) {
                ga.name = animations[i]["name"];
            }
            data_.gltfAnimation.emplace_back(ga);
        }
    }
    int buffers_size = buffers.size();
    utils::Base64 decoder;
    cout << "buffer begin" << endl;
    for (int i = 0; i < buffers_size; ++i) {
        vector<u8> buffer_data;
        if (buffers[i].contains("byteLength")) {
            cout << "buffer " << i << " byteLength=" << buffers[i]["byteLength"].get<int>() << endl;
        }
        if (buffers[i].contains("uri")) {
            std::string raw_data = buffers[i]["uri"];
            if (raw_data.find(".bin") != string::npos) {
                string bin_file = file_path.string() + "/" + raw_data;
                ifstream bin(bin_file, ios::in | ios::binary);
                if (!bin.is_open()) {
                    error_ = utils::format("cannot open buffer file {}", bin_file);
                    return;
                }
                char ch;
                while (bin.read(&ch, 1)) {
                    buffer_data.emplace_back(ch);
                }
                bin.close();
            }
            size_t pos = raw_data.find("base64");
            if (pos != string::npos) {
                string enc_text = raw_data.substr(pos + 7);
                buffer_data = decoder.decode(enc_text.data(), enc_text.size());
            }
        }
        data_.gltfBufferData.emplace_back(std::move(buffer_data));
    }
}

Result<GLTFData, std::string> GLTFParser::parse(const std::filesystem::path &filename) {
    GLTFParser parser(filename);
    if (parser.error_) {
        return Err(std::move(*parser.error_));
    }
    return Ok(std::move(parser.data_));
}

GLTFParser::GLTFParser(const std::filesystem::path &filename) {
    fstream gltf(filename, std::ios::in | std::ios::binary);
    if (!gltf.is_open()) {
        error_ = utils::format("cannot open {}", filename);
        return;
    }
    gltf.read((char *)&data_.header, sizeof(GLTFHeader));
    if (data_.header.magic == GLTF_MAGIC_NUMBER) {
        parseBinaryFormat(filename, gltf);
        return;
    } else {
        gltf.seekg(0, ios::beg);
    }

    nlohmann::json root;
    gltf >> root;
    if (gltf.fail()) {
        error_ = utils::format("cannot parse {}", filename);
        return;
    }
    parseJson(filename, root);

    gltf.close();
}

} // namespace vernon
