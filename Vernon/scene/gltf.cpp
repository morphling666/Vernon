#include "gltf.h"
#include "logger/logger.h"
#include "render/material/material.h"
#include "scene/assets.h"
#include "utils/base64.h"

using namespace std;
using namespace Eigen;

namespace vernon {

constexpr int max_attr_num = 4;

void GLTF::parserBinaryFormat(const std::filesystem::path &filename, fstream &gltf) {
    size_t chunk_bytes = header.length - sizeof(GLTFHeader);
    size_t chunk_pos = 0;
    while (chunk_pos < chunk_bytes) {
        uint32_t chunk_header[2];
        gltf.read((char *)chunk_header, sizeof(chunk_header));
        chunk_pos += sizeof(chunk_header);
        size_t chunkLength = chunk_header[0];
        vector<u8> content(chunkLength);
        gltf.read(reinterpret_cast<char *>(content.data()), chunkLength);
        if (chunk_header[1] == GLTF_CHUNK_JSON_TYPE) {
            // Json::Value root;
            // Json::Reader reader;
            // nlohmann::json root = nlohmann::json::parse(content, content + chunkLength);
            // bool parsingSuccessful = reader.parse(content, content + chunkLength, root);
            // if (!parsingSuccessful) {
            //     VLogging.getLogger("GLTF").VError("Parsing GLTF {} error", filename);
            //     return;
            // }
            nlohmann::json root = nlohmann::json::parse(content.data(), content.data() + chunkLength);
            jsonParser(filename, root);
        } else if (chunk_header[1] == GLTF_CHUNK_BIN_TYPE) {
            gltfBufferData[0] = std::move(content);
        }
        chunk_pos += chunkLength;
    }
    gltf.close();
}

void GLTF::jsonParser(const std::filesystem::path &filename, const nlohmann::json &root) {
    const nlohmann::json &asset = root["asset"];
    const nlohmann::json &scene = root["scene"];
    const nlohmann::json &scenes = root["scenes"];
    const nlohmann::json &nodes = root["nodes"];
    const nlohmann::json &materials = root["materials"];
    const nlohmann::json &meshes = root["meshes"];
    const nlohmann::json &accessors = root["accessors"];
    const nlohmann::json &bufferViews = root["bufferViews"];
    const nlohmann::json &buffers = root["buffers"];

    if (asset.contains("generator")) {
        generator = asset["generator"];
    }
    if (asset.contains("version")) {
        version = asset["version"];
    }
    int scene_index = scene.get<int>();
    // cout << scene_index << endl;
    int scenes_size = scenes.size();
    for (int i = 0; i < scenes_size; ++i) {
        GLTFScene gs;
        if (scenes[i].contains("name")) {
            // cout << scenes[i]["name"].asString() << endl;
            gs.name = scenes[i]["name"];
        }
        if (scenes[i].contains("nodes")) {
            const nlohmann::json &nodes_vec = scenes[i]["nodes"];
            int nodes_size = nodes_vec.size();
            for (int j = 0; j < nodes_size; ++j) {
                gs.nodes_index.emplace_back(nodes_vec[j].get<int>());
            }
        }
        gltfScene.emplace_back(gs);
    }
    cout << "node begin " << endl;
    int nodes_size = nodes.size();
    for (int i = 0; i < nodes_size; ++i) {
        GLTFNode gn;
        if (nodes[i].contains("mesh")) {
            // cout << nodes[i]["mesh"].asString()<<endl;
            gn.mesh_index = nodes[i]["mesh"];
        }
        if (nodes[i].contains("name")) {
            // cout << nodes[i]["name"].asString() << endl;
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
        gltfNode.emplace_back(gn);
    }
    cout << "material begin" << endl;
    int materials_size = materials.size();
    for (int i = 0; i < materials_size; ++i) {
        GLTFMaterial gm;
        if (materials[i].contains("doubleSided")) {
            gm.doubleSided = (materials[i]["doubleSided"] == "true");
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
        gltfMaterial.emplace_back(gm);
    }
    int meshes_size = meshes.size();
    cout << "mesh begin " << endl;
    for (int i = 0; i < meshes_size; ++i) {
        GLTFMesh gm;
        if (meshes[i].contains("name")) {
            // cout<<meshes[i]["name"].asString()<<endl;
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
                        // cout<<attr["POSITION"].asString()<<endl;
                        pri.attributes.POSITION = attr["POSITION"];
                    }
                    if (attr.contains("TANGENT")) {
                        pri.attributes.TANGENT = attr["TANGENT"];
                    }
                    if (attr.contains("NORMAL")) {
                        // cout<<attr["NORMAL"].asString()<<endl;
                        pri.attributes.NORMAL = attr["NORMAL"];
                    }
                    for (int j = 0; j < max_attr_num; ++j) {
                        string prefix = "TEXCOORD_";
                        string suffix = to_string(j);
                        string val_name = prefix + suffix;
                        if (attr.contains(val_name)) {
                            // cout<<attr["TEXCOORD_0"].asString()<<endl;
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
                    // cout<<primitive[j]["indices"].asString()<<endl;
                    pri.indices = primitive[j]["indices"];
                }
                if (primitive[j].contains("material")) {
                    // cout<<primitive[j]["material"].asString()<<endl;
                    pri.material = primitive[j]["material"];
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
        gltfMesh.emplace_back(gm);
    }
    // check textures exist
    if (root.contains("textures")) {
        const nlohmann::json &textures = root["textures"];
        u32 textures_size = textures.size();
        cout << "texture begin, size= " << textures_size << endl;
        for (u32 i = 0; i < textures_size; ++i) {
            GLTFTexture gt;
            if (textures[i].contains("sampler")) {
                // cout << textures[i]["sampler"].get<int>() << endl;
                gt.sampler = textures[i]["sampler"];
            }
            if (textures[i].contains("source")) {
                // cout << textures[i]["source"].get<int>() << endl;
                gt.source = textures[i]["source"];
            }
            gltfTexture.emplace_back(gt);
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
                // cout<<images[i]["name"].asString()<<endl;
                gi.name = images[i]["name"];
            }
            if (images[i].contains("bufferView")) {
                // cout<<images[i]["bufferView"].asString()<<endl;
                gi.bufferView = images[i]["bufferView"];
            }
            if (images[i].contains("mimeType")) {
                std::string mt = images[i]["mimeType"];
                if (mt == "image/png")
                    gi.mimeType = render::IMAGE_PNG;
                else if (mt == "image/jpeg")
                    gi.mimeType = render::IMAGE_JPEG;
            }
            if (images[i].contains("uri")) {
                std::string image_path = file_path.string() + "/" + images[i]["uri"].get<std::string>();
                gi.uri = image_path;
            }
            gltfImage.emplace_back(gi);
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
        gltfAccessor.emplace_back(ga);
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
        gltfBufferView.emplace_back(gb);
    }
    if (root.contains("samplers")) {
        const nlohmann::json &samplers = root["samplers"];
        cout << "sample begin" << endl;
        int samplers_size = samplers.size();
        for (int i = 0; i < samplers_size; ++i) {
            GLTFSampler gs;
            if (samplers[i].contains("magFilter")) {
                render::GLTextureParameter tex_param;
                tex_param.parameter_name = GL_TEXTURE_MAG_FILTER;
                int value = samplers[i]["magFilter"];
                if (value == 9728)
                    tex_param.parameter = GL_NEAREST;
                else if (value == 9729)
                    tex_param.parameter = GL_LINEAR;
                gs.texParams.emplace_back(tex_param);
            }
            if (samplers[i].contains("minFilter")) {
                render::GLTextureParameter tex_param;
                tex_param.parameter_name = GL_TEXTURE_MIN_FILTER;
                int value = samplers[i]["minFilter"];
                if (value == 9728)
                    tex_param.parameter = GL_NEAREST;
                else if (value == 9729)
                    tex_param.parameter = GL_LINEAR;
                else if (value == 9984)
                    tex_param.parameter = GL_NEAREST_MIPMAP_NEAREST;
                else if (value == 9985)
                    tex_param.parameter = GL_LINEAR_MIPMAP_NEAREST;
                else if (value == 9986)
                    tex_param.parameter = GL_NEAREST_MIPMAP_LINEAR;
                else if (value == 9987)
                    tex_param.parameter = GL_LINEAR_MIPMAP_LINEAR;
                gs.texParams.emplace_back(tex_param);
            }
            gltfSampler.emplace_back(gs);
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
            if (skins[i].contains("joints")) {
                const nlohmann::json &joints = skins[i]["joints"];
                int joints_size = joints.size();
                for (int j = 0; j < joints_size; ++j) {
                    gs.joints.emplace_back(joints[j].get<int>());
                }
            }
            if (skins[i].contains("skeleton")) {
                gs.skeleton = skins[i]["skeleton"];
            }
            gltfSkin.emplace_back(gs);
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
            gltfAnimation.emplace_back(ga);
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
                    VLogging.getLogger("GLTF").VError("bin file {} open failed!", bin_file);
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
        gltfBufferData.emplace_back(std::move(buffer_data));
        // cout<< "dec=" << buffer_data->size() << endl;
    }
}

void GLTF::loadGLTF(const std::filesystem::path &filename) {
    fstream gltf(filename, std::ios::in | std::ios::binary);
    if (!gltf.is_open()) {
        VLogging.getLogger("GLTF").VError("gltf file {} not found!", filename);
        return;
    }
    gltf.read((char *)&header, sizeof(GLTFHeader));
    if (header.magic == GLTF_MAGIC_NUMBER) {
        parserBinaryFormat(filename, gltf);
        return;
    } else {
        gltf.seekg(0, ios::beg);
    }
    // Json::Value root;
    // Json::Reader reader;
    nlohmann::json root;
    gltf >> root;
    // Check if the parsing was successful
    if (gltf.fail()) {
        VLogging.getLogger("GLTF").VError("parsing gltf file {} failed!", filename);
        return;
    }
    // bool parsingSuccessful = reader.parse(gltf, root);

    // if (!parsingSuccessful) {
    //     cout << "Error parsing the string" << endl;
    //     return;
    // }
    jsonParser(filename, root);

    gltf.close();
}

void GLTF::fillPositionData(int pos_idx, std::unordered_map<VertexId, VertexAttr> &vertex_attr, int primitive_id) {
    int pos_buffer_view = gltfAccessor[pos_idx].bufferView;
    int pos_buffer = gltfBufferView[pos_buffer_view].buffer;
    int pos_byte_stride = gltfBufferView[pos_buffer_view].byteStride;
    size_t pos_offset = gltfAccessor[pos_idx].byteOffset + gltfBufferView[pos_buffer_view].byteOffset;
    assert(gltfAccessor[pos_idx].componentType == FLOAT);

    float *pos_data = reinterpret_cast<float *>(gltfBufferData[pos_buffer].data() + pos_offset);
    int vert_idx = 0;
    cout << "pos stride=" << pos_byte_stride << endl;
    int stride = 3;
    if (pos_byte_stride != -1)
        stride = pos_byte_stride / sizeof(float);
    for (int l = 0; l < gltfAccessor[pos_idx].count; ++l) {
        assert(gltfAccessor[pos_idx].type == VEC3);
        Vector3f position(pos_data[0], pos_data[1], pos_data[2]);
        vertex_attr[vert_idx++].setAttr<f32>(VertexAttrTag(VertexAttrTag::Position), position);
        pos_data += stride;
    }
    cout << "total vert=" << vert_idx << endl;
}

void GLTF::fillFaceIndex(int indices_idx, geometry::DeformableMesh *mesh,
                         const std::unordered_map<VertexId, VertexAttr> &vertex_attr, int primitive_id) {
    int indices_buffer_view = gltfAccessor[indices_idx].bufferView;
    int indices_buffer = gltfBufferView[indices_buffer_view].buffer;
    int indices_byte_stride = gltfBufferView[indices_buffer_view].byteStride;
    size_t indices_offset = gltfAccessor[indices_idx].byteOffset + gltfBufferView[indices_buffer_view].byteOffset;
    std::string mesh_group_name = "MeshGroup" + std::to_string(primitive_id);
    auto *desc = mesh->getDescriptor();
    // add vertex first
    for (const auto &attr : vertex_attr) {
        desc->addVertex(attr.first, attr.second.getAttr<f32>(VertexAttrTag(VertexAttrTag::Position)));
    }
    cout << "face stride=" << indices_byte_stride << ",acc off=" << gltfAccessor[indices_idx].byteOffset << endl;
    int stride = 3;
    if (gltfAccessor[indices_idx].componentType == UNSIGNED_SHORT) {
        unsigned short *indices_data =
            reinterpret_cast<unsigned short *>(gltfBufferData[indices_buffer].data() + indices_offset);
        int face_idx = 0;
        if (indices_byte_stride != -1)
            stride = indices_byte_stride / sizeof(unsigned short);
        for (int l = 0; l < gltfAccessor[indices_idx].count; l += 3) {
            if (gltfAccessor[indices_idx].type == SCALAR) {
                vector<int> vert(3, 0);
                vert[0] = indices_data[0];
                vert[1] = indices_data[1];
                vert[2] = indices_data[2];
                // add face
                desc->addFace(face_idx++, vert, vertex_attr, mesh_group_name);
                indices_data += stride;
            }
        }
    } else if (gltfAccessor[indices_idx].componentType == UNSIGNED_INT) {
        unsigned int *indices_data =
            reinterpret_cast<unsigned int *>(gltfBufferData[indices_buffer].data() + indices_offset);
        cout << "size=" << gltfBufferView[indices_buffer_view].byteLength << ",off=" << indices_offset << endl;
        int face_idx = 0;
        if (indices_byte_stride != -1)
            stride = indices_byte_stride / sizeof(unsigned int);
        for (int l = 0; l < gltfAccessor[indices_idx].count; l += 3) {
            if (gltfAccessor[indices_idx].type == SCALAR) {
                vector<int> vert(3, 0);
                vert[0] = indices_data[0];
                vert[1] = indices_data[1];
                vert[2] = indices_data[2];
                // add face
                desc->addFace(face_idx++, vert, vertex_attr, mesh_group_name);
                indices_data += stride;
            } else {
                cout << "not scalar" << endl;
            }
        }
    } else {
        cout << "unsupported type" << endl;
    }
    // commit change
    mesh->commitDescriptor();
    // bake mesh
    mesh->build();
}

void GLTF::fillTexCoordData(vector<int> &tex_indices, std::unordered_map<VertexId, VertexAttr> &vertex_attr) {
    for (auto &tex_idx : tex_indices) {
        int tex_buffer_view = gltfAccessor[tex_idx].bufferView;
        int tex_buffer = gltfBufferView[tex_buffer_view].buffer;
        int tex_byte_stride = gltfBufferView[tex_buffer_view].byteStride;
        size_t tex_offset = gltfAccessor[tex_idx].byteOffset + gltfBufferView[tex_buffer_view].byteOffset;
        assert(gltfAccessor[tex_idx].componentType == FLOAT);
        float *tex_data = reinterpret_cast<float *>(gltfBufferData[tex_buffer].data() + tex_offset);
        int vert_idx = 0;
        int stride = 2;
        if (tex_byte_stride != -1)
            stride = tex_byte_stride / sizeof(float);
        for (int l = 0; l < gltfAccessor[tex_idx].count; ++l) {
            if (gltfAccessor[tex_idx].type == VEC2) {
                Vector2f tex(tex_data[0], tex_data[1]);
                vertex_attr[vert_idx++].setAttr<f32>(VertexAttrTag(VertexAttrTag::UV2), tex);
                tex_data += stride;
            }
        }
    }
}

void GLTF::fillNormalData(int norm_idx, std::unordered_map<VertexId, VertexAttr> &vertex_attr) {
    if (norm_idx == -1)
        return;
    int norm_buffer_view = gltfAccessor[norm_idx].bufferView;
    int norm_buffer = gltfBufferView[norm_buffer_view].buffer;
    int norm_byte_stride = gltfBufferView[norm_buffer_view].byteStride;
    size_t norm_offset = gltfAccessor[norm_idx].byteOffset + gltfBufferView[norm_buffer_view].byteOffset;
    assert(gltfAccessor[norm_idx].componentType == FLOAT);
    float *norm_data = reinterpret_cast<float *>(gltfBufferData[norm_buffer].data() + norm_offset);
    int vert_idx = 0;
    int stride = 3;
    if (norm_byte_stride != -1)
        stride = norm_byte_stride / sizeof(float);
    for (int l = 0; l < gltfAccessor[norm_idx].count; ++l) {
        if (gltfAccessor[norm_idx].type == VEC3) {
            vertex_attr[vert_idx++].setAttr<f32>(VertexAttrTag(VertexAttrTag::Normal),
                                                 Vector3f(norm_data[0], norm_data[1], norm_data[2]));
            norm_data += stride;
        }
    }
}

void GLTF::fillJointData(vector<int> &joint_indices, int skin_idx,
                         std::unordered_map<VertexId, VertexAttr> &vertex_attr) {
    for (auto &joint_idx : joint_indices) {
        int joint_buffer_view = gltfAccessor[joint_idx].bufferView;
        int joint_buffer = gltfBufferView[joint_buffer_view].buffer;
        int joint_byte_stride = gltfBufferView[joint_buffer_view].byteStride;
        size_t joint_offset = gltfAccessor[joint_idx].byteOffset + gltfBufferView[joint_buffer_view].byteOffset;
        if (gltfAccessor[joint_idx].componentType == UNSIGNED_SHORT) {
            unsigned short *joint_data =
                reinterpret_cast<unsigned short *>(gltfBufferData[joint_buffer].data() + joint_offset);
            int vert_idx = 0;
            for (int l = 0; l < gltfAccessor[joint_idx].count; ++l) {
                // vector<int> joint;
                Eigen::Vector4i joint(-1, -1, -1, -1);
                int stride = 0;
                if (gltfAccessor[joint_idx].type == SCALAR) {
                    joint(0) = joint_data[0];
                    stride = 1;
                } else if (gltfAccessor[joint_idx].type == VEC2) {
                    joint(0) = joint_data[0];
                    joint(1) = joint_data[1];
                    stride = 2;
                } else if (gltfAccessor[joint_idx].type == VEC3) {
                    joint(0) = joint_data[0];
                    joint(1) = joint_data[1];
                    joint(2) = joint_data[2];
                    stride = 3;
                } else if (gltfAccessor[joint_idx].type == VEC4) {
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
                // cout<<"type="<<gltfAccessor[joint_idx].type<<",stride="<<stride<<endl;
                joint_data += stride;

                vector<Joint *> mesh_joint;
                // cout<<"gltf vert="<<vert_idx<<endl;
                for (auto &jo : joint) {
                    Joint *tmp = joints[gltfSkin[skin_idx].joints[jo]];
                    // cout<<"jo="<<gltfSkin[skin_idx].joints[jo]<<endl;
                    mesh_joint.emplace_back(tmp);
                }
                // cout<<"gltf vert="<<vert_idx<<endl;
                vertex_attr[vert_idx++].setAttr<i32>(VertexAttrTag(VertexAttrTag::JointIndex), joint);
                // mesh->setVertexJoint(vert_idx++, mesh_joint);
            }
        } else {
            cout << "joint type=" << gltfAccessor[joint_idx].componentType << endl;
        }
    }
}

void GLTF::fillWeightData(vector<int> &weight_indices, std::unordered_map<VertexId, VertexAttr> &vertex_attr) {
    if (!weight_indices.size())
        return;
    for (auto &weight_idx : weight_indices) {
        int weight_buffer_view = gltfAccessor[weight_idx].bufferView;
        int weight_buffer = gltfBufferView[weight_buffer_view].buffer;
        int weight_stride = gltfBufferView[weight_buffer_view].byteStride;
        size_t weight_offset = gltfAccessor[weight_idx].byteOffset + gltfBufferView[weight_buffer_view].byteOffset;
        if (gltfAccessor[weight_idx].componentType == FLOAT) {
            float *weight_data = reinterpret_cast<float *>(gltfBufferData[weight_buffer].data() + weight_offset);
            int vert_idx = 0;
            for (int l = 0; l < gltfAccessor[weight_idx].count; ++l) {
                // vector<float> weights;
                Eigen::Vector4f weights(0, 0, 0, 0);
                int stride = 0;
                if (gltfAccessor[weight_idx].type == SCALAR) {
                    weights(0) = weight_data[0];
                    stride = 1;
                } else if (gltfAccessor[weight_idx].type == VEC2) {
                    weights(0) = weight_data[0];
                    weights(1) = weight_data[1];
                    stride = 2;
                } else if (gltfAccessor[weight_idx].type == VEC3) {
                    weights(0) = weight_data[0];
                    weights(1) = weight_data[1];
                    weights(2) = weight_data[2];
                    stride = 3;
                } else if (gltfAccessor[weight_idx].type == VEC4) {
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
                vertex_attr[vert_idx++].setAttr<f32>(VertexAttrTag(VertexAttrTag::JointWeight), weights);
                // mesh->setVertexWeight(vert_idx++, weights);
            }
        } else {
            cout << "weight type=" << gltfAccessor[weight_idx].componentType << endl;
        }
    }
}

void GLTF::fillSkinData(int skin_idx) {
    if (skin_idx == -1)
        return;
    int invBindMatrices_idx = gltfSkin[skin_idx].inverseBindMatrices;
    int invBindMatrices_buffer_view = gltfAccessor[invBindMatrices_idx].bufferView;
    int invBindMatrices_buffer = gltfBufferView[invBindMatrices_buffer_view].buffer;
    int invBindMatrices_stride = gltfBufferView[invBindMatrices_buffer_view].byteStride;
    size_t invBindMatrices_offset =
        gltfAccessor[invBindMatrices_idx].byteOffset + gltfBufferView[invBindMatrices_buffer_view].byteOffset;
    assert(gltfAccessor[invBindMatrices_idx].componentType == FLOAT);
    float *invBindMatrices_data =
        reinterpret_cast<float *>(gltfBufferData[invBindMatrices_buffer].data() + invBindMatrices_offset);
    std::vector<Eigen::Matrix4f> invBindMatrices;
    int stride = 16;
    if (invBindMatrices_stride != -1)
        stride = invBindMatrices_stride / sizeof(float);
    for (int l = 0; l < gltfAccessor[invBindMatrices_idx].count; ++l) {
        if (gltfAccessor[invBindMatrices_idx].type == MAT4) {
            Eigen::Matrix4f invBindMatrix;
            for (int i = 0; i < 4; ++i) {
                for (int j = 0; j < 4; ++j) {
                    // invBindMatrix[i][j] = invBindMatrices_data[i * 4 + j];
                    // col-major
                    invBindMatrix(j, i) = invBindMatrices_data[i * 4 + j];
                }
            }
            invBindMatrices.emplace_back(invBindMatrix);
            invBindMatrices_data += stride;
        }
    }
    int joints_size = gltfSkin[skin_idx].joints.size();
    int root_node = gltfSkin[skin_idx].skeleton;
    for (int i = 0; i < joints_size; ++i) {
        // cout<<"joint id="<<gltfSkin[skin_idx].joints[i]<<endl;
        joints[gltfSkin[skin_idx].joints[i]]->invBindMatrix = invBindMatrices[i];
        joints[gltfSkin[skin_idx].joints[i]]->bindMatrix = invBindMatrices[i].inverse();
    }
    if (root_node != -1)
        skeleton->set_skeleton(joints[root_node]);
}

void GLTF::fillAnimationSamperInputData(int input_idx, KeyFrame &keyFrame) {
    int input_buffer_view = gltfAccessor[input_idx].bufferView;
    int input_buffer = gltfBufferView[input_buffer_view].buffer;
    int input_byte_stride = gltfBufferView[input_buffer_view].byteStride;
    size_t input_offset = gltfAccessor[input_idx].byteOffset + gltfBufferView[input_buffer_view].byteOffset;
    // cout << "input type=" << gltfAccessor[input_idx].componentType << " "
    //     << gltfAccessor[input_idx].type << endl;
    assert(gltfAccessor[input_idx].componentType == FLOAT);
    int stride = 1;
    if (input_byte_stride != -1)
        stride = input_byte_stride / sizeof(float);
    float *input_data = reinterpret_cast<float *>(gltfBufferData[input_buffer].data() + input_offset);
    keyFrame.timeStamp.resize(gltfAccessor[input_idx].count);
    for (int l = 0; l < gltfAccessor[input_idx].count; ++l) {
        if (gltfAccessor[input_idx].type == SCALAR) {
            float timestamp = input_data[0];
            keyFrame.timeStamp[l] = timestamp;
            input_data += stride;
            // cout<<"frame="<<timestamp<<endl;
        }
    }
}

void GLTF::fillAnimationSamperOutputData(int output_idx, KeyFrame &keyFrame) {
    int output_buffer_view = gltfAccessor[output_idx].bufferView;
    int output_buffer = gltfBufferView[output_buffer_view].buffer;
    int output_byte_stride = gltfBufferView[output_buffer_view].byteStride;
    size_t output_offset = gltfAccessor[output_idx].byteOffset + gltfBufferView[output_buffer_view].byteOffset;
    // cout << "output type=" << gltfAccessor[output_idx].componentType << " "
    //     << gltfAccessor[output_idx].type << endl;
    assert(gltfAccessor[output_idx].componentType == FLOAT);

    float *output_data = reinterpret_cast<float *>(gltfBufferData[output_buffer].data() + output_offset);
    keyFrame.transform.resize(gltfAccessor[output_idx].count);
    for (int l = 0; l < gltfAccessor[output_idx].count; ++l) {
        int stride = 0;
        if (gltfAccessor[output_idx].type == VEC3) {
            Vector3f output_frame(output_data[0], output_data[1], output_data[2]);
            keyFrame.transform[l] = output_frame;
            stride = 3;
        } else if (gltfAccessor[output_idx].type == VEC4) {
            Vector4f output_frame(output_data[0], output_data[1], output_data[2], output_data[3]);
            keyFrame.transform[l] = output_frame;
            stride = 4;
        }
        // cout<<"trans="<<keyFrame.transform[l]<<endl;
        if (output_byte_stride != -1)
            stride = output_byte_stride / sizeof(float);
        output_data += stride;
    }
}

void GLTF::recursiveGLTFNodeHandle(Scene *scene, GLTFNode &node, Eigen::Matrix4f &parent_trans) {
    int node_size = node.children.size();
    Matrix3d rot = node.rotation.toRotationMatrix();
    // cout<<"rot="<<rot<<endl;
    Eigen::Matrix4f rotation = Eigen::Matrix4f::Identity();
    // scale = glm::scale(scale, glm::vec3(node.scale.x(), node.scale.y(), node.scale.z()));
    Eigen::Matrix4f scale = utils::scale<float, 3>(Eigen::Matrix4f::Identity(),
                                                   Eigen::Vector3f(node.scale.x(), node.scale.y(), node.scale.z()));
    Eigen::Matrix4f translation = utils::translate<float, 3>(
        Eigen::Matrix4f::Identity(), Eigen::Vector3f(node.translation.x(), node.translation.y(), node.translation.z()));
    // cout<<"trans="<<node.translation<<endl;
    rotation.block(0, 0, 3, 3) = rot.cast<f32>();
    Eigen::Matrix4f transform = node.transform.cast<f32>();

    // parent_trans * transform
    transform = parent_trans * transform * translation * rotation * scale;
    if (!node_size) {
        if (node.mesh_index != -1) {
            // std::shared_ptr<geometry::PolygonMesh> obj = std::make_shared<geometry::PolygonMesh>();
            std::shared_ptr<Object> obj = std::make_shared<Object>();
            int mesh_idx = node.mesh_index;
            int skin_idx = node.skin;
            fillSkinData(skin_idx);
            for (size_t k = 0; k < gltfMesh[mesh_idx].primitives.size(); ++k) {
                int pos_idx = gltfMesh[mesh_idx].primitives[k].attributes.POSITION;
                int norm_idx = gltfMesh[mesh_idx].primitives[k].attributes.NORMAL;

                int indices_idx = gltfMesh[mesh_idx].primitives[k].indices;
                int material_idx = gltfMesh[mesh_idx].primitives[k].material;

                auto mesh = std::make_shared<DeformableMesh>();
                auto *mesh_comp = obj->addGeometryComponent<DeformableMeshComponent>(gltfMesh[mesh_idx].name);
                mesh_comp->setMesh(mesh);

                std::unordered_map<VertexId, VertexAttr> vertex_attrs;
                // position data fill
                cout << "pos data" << endl;
                fillPositionData(pos_idx, vertex_attrs, k);
                // tex coord data fill
                cout << "tex data" << endl;
                fillTexCoordData(gltfMesh[mesh_idx].primitives[k].attributes.TEXCOORD, vertex_attrs);
                // normal data fill
                cout << "normal data" << endl;
                fillNormalData(norm_idx, vertex_attrs);
                cout << "joint data" << endl;
                fillJointData(gltfMesh[mesh_idx].primitives[k].attributes.JOINTS, skin_idx, vertex_attrs);
                cout << "weight data" << endl;
                fillWeightData(gltfMesh[mesh_idx].primitives[k].attributes.WEIGHTS, vertex_attrs);

                // face index fill
                cout << "face data"
                     << ", index=" << indices_idx << endl;
                fillFaceIndex(indices_idx, mesh.get(), vertex_attrs, k);
                // material data fill
                cout << "material data" << endl;
                if (material_idx != -1) {
                    std::string mesh_group_name = "MeshGroup" + std::to_string(k);
                    if (materialIndexToId.count(material_idx)) {
                        // material already exist
                        render::MaterialId id = materialIndexToId[material_idx];
                        // mesh->applyMaterial(assets_manager.getMaterialById(id), mesh_group_name);
                    } else {
                        int norm_tex_id = gltfMaterial[material_idx].normalTexture.index;
                        int base_color_id = gltfMaterial[material_idx].pbrMetallicRoughness.baseColorTexture.index;
                        int emissive_tex_id = gltfMaterial[material_idx].emissiveTexture.index;
                        int occlusion_tex_id = gltfMaterial[material_idx].occlusionTexture.index;
                        auto pbr = utils::makeCopyOnWrite<render::PBRMaterial>(
                            gltfMaterial[material_idx].pbrMetallicRoughness.roughnessFactor,
                            gltfMaterial[material_idx].pbrMetallicRoughness.metallicFactor);
                        auto *pbr_material = pbr.sharedWrite();
                        pbr_material->setName(gltfMaterial[material_idx].name);
                        pbr_material->setBaseColorFactor(
                            gltfMaterial[material_idx].pbrMetallicRoughness.baseColorFactor);
                        pbr_material->setEmissiveFactor(gltfMaterial[material_idx].emissiveFactor);

                        if (norm_tex_id != -1) {
                            int normSampler = gltfTexture[norm_tex_id].sampler;

                            int source = gltfTexture[norm_tex_id].source;
                            int image_buffer_view = gltfImage[source].bufferView;
                            render::Texture2D normal_map;
                            if (image_buffer_view != -1) {
                                int image_buffer = gltfBufferView[image_buffer_view].buffer;
                                size_t image_bytes = gltfBufferView[image_buffer_view].byteLength;
                                size_t image_offset = gltfBufferView[image_buffer_view].byteOffset;
                                uint8_t *image_data =
                                    reinterpret_cast<uint8_t *>(gltfBufferData[image_buffer].data() + image_offset);
                                normal_map.createTexture(image_data, image_bytes, gltfSampler[normSampler].texParams,
                                                         true);
                                pbr_material->setNormalMap(normal_map);
                            } else if (gltfImage[source].uri.size()) {
                                normal_map.createTexture(gltfImage[source].uri, gltfSampler[normSampler].texParams,
                                                         true);
                                pbr_material->setNormalMap(normal_map);
                            }
                        }
                        if (base_color_id == -1) {
                            Vector3f base_color(0.7216, 0.451, 0.2);
                            pbr_material->setAlbedoColor(base_color);
                        } else {
                            render::Texture2D albedo_map;
                            int diffuseSampler = gltfTexture[base_color_id].sampler;

                            int source = gltfTexture[base_color_id].source;
                            int image_buffer_view = gltfImage[source].bufferView;
                            if (image_buffer_view != -1) {
                                int image_buffer = gltfBufferView[image_buffer_view].buffer;
                                size_t image_bytes = gltfBufferView[image_buffer_view].byteLength;
                                size_t image_offset = gltfBufferView[image_buffer_view].byteOffset;
                                uint8_t *image_data =
                                    reinterpret_cast<uint8_t *>(gltfBufferData[image_buffer].data() + image_offset);
                                albedo_map.createTexture(image_data, image_bytes, gltfSampler[diffuseSampler].texParams,
                                                         true);
                                pbr_material->setAlbedoMap(albedo_map);
                            } else if (gltfImage[source].uri.size()) {
                                albedo_map.createTexture(gltfImage[source].uri, gltfSampler[diffuseSampler].texParams,
                                                         true);
                                pbr_material->setAlbedoMap(albedo_map);
                            }
                        }
                        if (emissive_tex_id != -1) {
                            int emissiveSampler = gltfTexture[emissive_tex_id].sampler;
                            render::Texture2D emissive_map;
                            int source = gltfTexture[emissive_tex_id].source;
                            int image_buffer_view = gltfImage[source].bufferView;
                            if (image_buffer_view != -1) {
                                int image_buffer = gltfBufferView[image_buffer_view].buffer;
                                size_t image_bytes = gltfBufferView[image_buffer_view].byteLength;
                                size_t image_offset = gltfBufferView[image_buffer_view].byteOffset;
                                uint8_t *image_data =
                                    reinterpret_cast<uint8_t *>(gltfBufferData[image_buffer].data() + image_offset);
                                emissive_map.createTexture(image_data, image_bytes,
                                                           gltfSampler[emissiveSampler].texParams, true);
                                pbr_material->setEmissiveMap(emissive_map);
                            } else if (gltfImage[source].uri.size()) {
                                emissive_map.createTexture(gltfImage[source].uri,
                                                           gltfSampler[emissiveSampler].texParams, true);
                                pbr_material->setEmissiveMap(emissive_map);
                            }
                        }
                        if (occlusion_tex_id != -1) {
                            render::Texture2D occlusion_map;
                            pbr_material->setStrength(gltfMaterial[material_idx].occlusionTexture.strength);
                            int occlusionSampler = gltfTexture[occlusion_tex_id].sampler;

                            int source = gltfTexture[occlusion_tex_id].source;
                            int image_buffer_view = gltfImage[source].bufferView;
                            if (image_buffer_view != -1) {
                                int image_buffer = gltfBufferView[image_buffer_view].buffer;
                                size_t image_bytes = gltfBufferView[image_buffer_view].byteLength;
                                size_t image_offset = gltfBufferView[image_buffer_view].byteOffset;
                                uint8_t *image_data =
                                    reinterpret_cast<uint8_t *>(gltfBufferData[image_buffer].data() + image_offset);
                                occlusion_map.createTexture(image_data, image_bytes,
                                                            gltfSampler[occlusionSampler].texParams, true);
                                pbr_material->setOcclusionMap(occlusion_map);
                            } else if (gltfImage[source].uri.size()) {
                                occlusion_map.createTexture(gltfImage[source].uri,
                                                            gltfSampler[occlusionSampler].texParams, true);
                                pbr_material->setOcclusionMap(occlusion_map);
                            }
                        }
                        // materialIndexToId[material_idx] = assets_manager.registerMaterial(pbr_material);
                        mesh_comp->setMaterial(pbr, mesh_group_name);
                    }
                }
                // bake transform in gltf
                mesh_comp->homogeneousTransform(transform, utils::Transform3f::ImplUpdate);
            }

            scene->addObject(obj);
        }
    } else {
        for (int i = 0; i < node_size; ++i) {
            int node_idx = node.children[i];
            // cout<<"node idx="<<node_idx<<endl;
            recursiveGLTFNodeHandle(scene, gltfNode[node_idx], transform);
        }
    }
}

void GLTF::recursiveBuildSkeleton(std::vector<Joint *> &children, int node_index, GLTFNode &node,
                                  Eigen::Matrix4f &parent_trans) {
    int node_size = node.children.size();
    Matrix3d rot = node.rotation.toRotationMatrix();
    // cout<<"rot="<<rot<<endl;
    Eigen::Matrix4f scale = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f translation = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f rotation = Eigen::Matrix4f::Identity();
    scale = utils::scale<float, 3>(scale, Eigen::Vector3f(node.scale.x(), node.scale.y(), node.scale.z()));
    translation = utils::translate<float, 3>(
        translation, Eigen::Vector3f(node.translation.x(), node.translation.y(), node.translation.z()));
    // cout<<"trans="<<node.translation<<endl;
    rotation.block(0, 0, 3, 3) = rot.cast<f32>();
    Eigen::Matrix4f transform = node.transform.cast<f32>();

    Eigen::Matrix4f tmp = transform * translation * rotation * scale;
    transform = parent_trans * tmp;
    Joint *joint = new Joint(node_index, transform);
    joint->transform = tmp;

    joints[node_index] = joint;
    if (node_size) {
        std::vector<Joint *> ch;
        for (int i = 0; i < node_size; ++i) {
            int node_idx = node.children[i];
            recursiveBuildSkeleton(ch, node_idx, gltfNode[node_idx], transform);
        }
        // cout<<"chilren size="<<ch.size()<<",ref value="<<node_size<<endl;
        skeleton->insertChildrenJoints(joint, ch);
    }
    children.emplace_back(joint);
}

void GLTF::addToScene(Scene *scene) {
    for (size_t i = 0; i < gltfScene.size(); ++i) {
        // build skeleton hierarchy
        Eigen::Matrix4f identity = Eigen::Matrix4f::Identity();
        Joint *root_node = new Joint(-1, identity);
        skeleton.reset(new Skeleton(root_node));
        std::vector<Joint *> children;
        for (size_t j = 0; j < gltfScene[i].nodes_index.size(); ++j) {
            int node_idx = gltfScene[i].nodes_index[j];
            Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
            recursiveBuildSkeleton(children, node_idx, gltfNode[node_idx], transform);
        }
        // cout<<"chilren size="<<children.size()<<",ref
        // value="<<gltfScene[i].nodes_index.size()<<endl;
        skeleton->insertChildrenJoints(skeleton->root, children);
        gltfSkeleton.emplace_back(std::move(skeleton));
        gltfJoint.emplace_back(joints);

        for (size_t j = 0; j < gltfScene[i].nodes_index.size(); ++j) {
            int node_idx = gltfScene[i].nodes_index[j];
            Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
            recursiveGLTFNodeHandle(scene, gltfNode[node_idx], transform);
        }
    }
    cout << "start animation" << endl;
    for (size_t i = 0; i < gltfAnimation.size(); ++i) {
        for (size_t j = 0; j < gltfAnimation[i].samplers.size(); ++j) {
            int input_idx = gltfAnimation[i].samplers[j].input;
            int output_idx = gltfAnimation[i].samplers[j].output;
            KeyFrame keyFrame;
            keyFrame.interpolation = gltfAnimation[i].samplers[j].interpolation;
            fillAnimationSamperInputData(input_idx, keyFrame);
            fillAnimationSamperOutputData(output_idx, keyFrame);
            gltfKeyFrame.emplace_back(keyFrame);
        }

        cout << "animation: " << i << endl;
        for (size_t j = 0; j < gltfAnimation[i].channels.size(); ++j) {
            // cout<<"    channel: "<<j<<", node =
            // "<<gltfAnimation[i].channels[j].node<<endl;
            vector<float> timestamp;
            int node_idx = gltfAnimation[i].channels[j].node;
            int sampler_idx = gltfAnimation[i].channels[j].sampler;
            string path = gltfAnimation[i].channels[j].path;
            gltfKeyFrame[sampler_idx].node = node_idx;
            timestamp = gltfKeyFrame[sampler_idx].timeStamp;
            if (path == "translation") {
                gltfKeyFrame[sampler_idx].type = TransformType::Translation;
            } else if (path == "scale") {
                gltfKeyFrame[sampler_idx].type = TransformType::Scale;
            } else if (path == "rotation") {
                gltfKeyFrame[sampler_idx].type = TransformType::Rotation;
            }
            // int k = timestamp.size();
            // for(int dd = 0; dd < k; ++dd) {
            //     cout<<"time stamp="<<timestamp[dd]<<endl;
            //     cout<<"transform="<<gltfKeyFrame[sampler_idx].transform[dd]<<endl;
            // }
        }
    }
    unique_ptr<SkinAnimation> animation(new SkinAnimation());
    animation->loadSkeleton(gltfSkeleton);
    animation->loadSkinAnimation(gltfKeyFrame, gltfJoint);
    // scene->loadGLTFAnimation(animation);
    gltfScene.clear();
    gltfNode.clear();
    gltfMaterial.clear();
    gltfMesh.clear();
    gltfAccessor.clear();
    gltfTexture.clear();
    gltfImage.clear();
    gltfSampler.clear();
    gltfBufferView.clear();
    gltfSkin.clear();
    gltfAnimation.clear();
    for (auto it = gltfJoint.begin(); it != gltfJoint.end(); ++it) {
        it->clear();
    }
    gltfJoint.clear();

    for (auto &frame : gltfKeyFrame) {
        frame.timeStamp.clear();
        frame.transform.clear();
    }
    gltfKeyFrame.clear();
    gltfBufferData.clear();
    // sc->AddObject();
}

} // namespace vernon
