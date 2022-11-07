#include "gltf.h"
#include <iostream>
using namespace std;
using namespace Eigen;

namespace Vernon {

GLTFScene::GLTFScene() {}
GLTFScene::GLTFScene(const GLTFScene &gs) {
    name = gs.name;
    nodes_index = gs.nodes_index;
}

GLTFScene &GLTFScene::operator=(const GLTFScene &gs) {
    name = gs.name;
    nodes_index = gs.nodes_index;
    return *this;
}

GLTFNode::GLTFNode() {
    rotation = Quaterniond::Identity();
    scale.x() = 1.0f;
    scale.y() = 1.0f;
    scale.z() = 1.0f;
    translation = Vector3d::Zero();
    transform = Matrix4d::Identity();
}

GLTFNode::GLTFNode(const GLTFNode &sn) {
    name = sn.name;
    rotation = sn.rotation;
    scale = sn.scale;
    translation = sn.translation;
    transform = sn.transform;
    children = sn.children;
    mesh_index = sn.mesh_index;
    skin = sn.skin;
}

GLTFNode &GLTFNode::operator=(const GLTFNode &sn) {
    name = sn.name;
    rotation = sn.rotation;
    scale = sn.scale;
    translation = sn.translation;
    transform = sn.transform;
    children = sn.children;
    mesh_index = sn.mesh_index;
    skin = sn.skin;
    return *this;
}

PBRMetallicRoughness::PBRMetallicRoughness() {
    baseColorFactor = Vector4f::Ones();
}

PBRMetallicRoughness::PBRMetallicRoughness(const PBRMetallicRoughness &pmr) {
    baseColorFactor = pmr.baseColorFactor;
    baseColorTexture = pmr.baseColorTexture;
    metallicFactor = pmr.metallicFactor;
    roughnessFactor = pmr.roughnessFactor;
}

PBRMetallicRoughness &
PBRMetallicRoughness::operator=(const PBRMetallicRoughness &pmr) {
    baseColorFactor = pmr.baseColorFactor;
    baseColorTexture = pmr.baseColorTexture;
    metallicFactor = pmr.metallicFactor;
    roughnessFactor = pmr.roughnessFactor;
    return *this;
}

GLTFMaterial::GLTFMaterial() { emissiveFactor.setZero(); }

GLTFMaterial::GLTFMaterial(const GLTFMaterial &gm) {
    doubleSided = gm.doubleSided;
    name = gm.name;
    pbrMetallicRoughness = gm.pbrMetallicRoughness;
    normalTexture = gm.normalTexture;
    occlusionTexture = gm.occlusionTexture;
    emissiveTexture = gm.emissiveTexture;
    emissiveFactor = gm.emissiveFactor;
    alphaMode = gm.alphaMode;
    alphaCutoff = gm.alphaCutoff;
}

GLTFMaterial &GLTFMaterial::operator=(const GLTFMaterial &gm) {
    doubleSided = gm.doubleSided;
    name = gm.name;
    pbrMetallicRoughness = gm.pbrMetallicRoughness;
    normalTexture = gm.normalTexture;
    occlusionTexture = gm.occlusionTexture;
    emissiveTexture = gm.emissiveTexture;
    emissiveFactor = gm.emissiveFactor;
    alphaMode = gm.alphaMode;
    alphaCutoff = gm.alphaCutoff;
    return *this;
}

GLTFMesh::GLTFMesh() {}

GLTFMesh::GLTFMesh(const GLTFMesh &gm) {
    name = gm.name;
    primitives = gm.primitives;
}

GLTFMesh &GLTFMesh::operator=(const GLTFMesh &gm) {
    name = gm.name;
    primitives = gm.primitives;
    return *this;
}

GLTFTexture::GLTFTexture() {}

GLTFTexture::GLTFTexture(const GLTFTexture &gt) {
    sampler = gt.sampler;
    source = gt.source;
}

GLTFTexture &GLTFTexture::operator=(const GLTFTexture &gt) {
    sampler = gt.sampler;
    source = gt.source;
    return *this;
}

GLTFAccessor::GLTFAccessor() {}

GLTFAccessor::GLTFAccessor(const GLTFAccessor &ga) {
    bufferView = ga.bufferView;
    componentType = ga.componentType;
    count = ga.count;
    max_value = ga.max_value;
    min_value = ga.min_value;
    byteOffset = ga.byteOffset;
    type = ga.type;
}

GLTFAccessor &GLTFAccessor::operator=(const GLTFAccessor &ga) {
    bufferView = ga.bufferView;
    componentType = ga.componentType;
    count = ga.count;
    max_value = ga.max_value;
    min_value = ga.min_value;
    byteOffset = ga.byteOffset;
    type = ga.type;
    return *this;
}

GLTFSampler::GLTFSampler() { texParams.reserve(2); }

GLTFSampler::GLTFSampler(const GLTFSampler &gs) { texParams = gs.texParams; }

GLTFSampler &GLTFSampler::operator=(const GLTFSampler &gs) {
    texParams = gs.texParams;
    return *this;
}

GLTFSkin::GLTFSkin() {}

GLTFSkin::GLTFSkin(const GLTFSkin &gs) {
    inverseBindMatrices = gs.inverseBindMatrices;
    joints = gs.joints;
    skeleton = gs.skeleton;
}

GLTFSkin &GLTFSkin::operator=(const GLTFSkin &gs) {
    inverseBindMatrices = gs.inverseBindMatrices;
    joints = gs.joints;
    skeleton = gs.skeleton;
    return *this;
}

GLTFAnimation::GLTFAnimation() {}
GLTFAnimation::GLTFAnimation(const GLTFAnimation &ga) {
    channels = ga.channels;
    samplers = ga.samplers;
    name = ga.name;
}

GLTFAnimation &GLTFAnimation::operator=(const GLTFAnimation &ga) {
    channels = ga.channels;
    samplers = ga.samplers;
    name = ga.name;
    return *this;
}

GLTF::GLTF() {}

void GLTF::parserBinaryFormat(std::string &filename, fstream &gltf) {
    size_t chunk_bytes = header.length - sizeof(GLTFHeader);
    size_t chunk_pos = 0;
    while (chunk_pos < chunk_bytes) {
        uint32_t chunk_header[2];
        gltf.read((char *)chunk_header, sizeof(chunk_header));
        chunk_pos += sizeof(chunk_header);
        size_t chunkLength = chunk_header[0];
        char *content = new char[chunkLength];
        gltf.read(content, chunkLength);
        if (chunk_header[1] == GLTF_CHUNK_JSON_TYPE) {
            // cout << "json" << endl;
            Json::Value root;
            Json::Reader reader;
            bool parsingSuccessful =
                reader.parse(content, content + chunkLength, root);
            if (!parsingSuccessful) {
                cout << "Error parsing the string" << endl;
                return;
            }
            jsonParser(filename, root);
        } else if (chunk_header[1] == GLTF_CHUNK_BIN_TYPE) {
            // cout << "bin=" << chunkLength << endl;
            unique_ptr<vector<uint8_t>> bin_data(
                new vector<uint8_t>(content, content + chunkLength));
            gltfBufferData[0] = std::move(bin_data);
        }
        chunk_pos += chunkLength;
        delete[] content;
    }
    gltf.close();
}

void GLTF::jsonParser(std::string &filename, Json::Value &root) {
    const Json::Value asset = root["asset"];
    const Json::Value scene = root["scene"];
    const Json::Value scenes = root["scenes"];
    const Json::Value nodes = root["nodes"];
    const Json::Value materials = root["materials"];
    const Json::Value meshes = root["meshes"];
    const Json::Value textures = root["textures"];
    const Json::Value images = root["images"];
    const Json::Value accessors = root["accessors"];
    const Json::Value bufferViews = root["bufferViews"];
    const Json::Value samples = root["samplers"];
    const Json::Value buffers = root["buffers"];
    const Json::Value skins = root["skins"];
    const Json::Value animations = root["animations"];
    if (asset.isMember("generator")) {
        generator = asset["generator"].asString();
    }
    if (asset.isMember("version")) {
        version = asset["version"].asString();
    }
    int scene_index = stoi(scene.asString());
    // cout << scene_index << endl;
    int scenes_size = scenes.size();
    for (int i = 0; i < scenes_size; ++i) {
        GLTFScene gs;
        if (scenes[i].isMember("name")) {
            // cout << scenes[i]["name"].asString() << endl;
            gs.name = scenes[i]["name"].asString();
        }
        if (scenes[i].isMember("nodes")) {
            const Json::Value nodes_vec = scenes[i]["nodes"];
            int nodes_size = nodes_vec.size();
            for (int j = 0; j < nodes_size; ++j) {
                gs.nodes_index.emplace_back(stoi(nodes_vec[j].asString()));
            }
        }
        gltfScene.emplace_back(gs);
    }
    cout << "node begin " << endl;
    int nodes_size = nodes.size();
    for (int i = 0; i < nodes_size; ++i) {
        GLTFNode gn;
        if (nodes[i].isMember("mesh")) {
            // cout << nodes[i]["mesh"].asString()<<endl;
            gn.mesh_index = stoi(nodes[i]["mesh"].asString());
        }
        if (nodes[i].isMember("name")) {
            // cout << nodes[i]["name"].asString() << endl;
            gn.name = nodes[i]["name"].asString();
        }
        if (nodes[i].isMember("rotation")) {
            const Json::Value rotation_vec = nodes[i]["rotation"];
            Quaterniond rotate;
            rotate.x() = stod(rotation_vec[0].asString());
            rotate.y() = stod(rotation_vec[1].asString());
            rotate.z() = stod(rotation_vec[2].asString());
            rotate.w() = stod(rotation_vec[3].asString());
            gn.rotation = rotate;
        }
        if (nodes[i].isMember("scale")) {
            const Json::Value scale_vec = nodes[i]["scale"];
            Vector3d scale;
            scale.x() = stod(scale_vec[0].asString());
            scale.y() = stod(scale_vec[1].asString());
            scale.z() = stod(scale_vec[2].asString());
            gn.scale = scale;
        }
        if (nodes[i].isMember("translation")) {
            const Json::Value translation_vec = nodes[i]["translation"];
            Vector3d trans;
            trans.x() = stod(translation_vec[0].asString());
            trans.y() = stod(translation_vec[1].asString());
            trans.z() = stod(translation_vec[2].asString());
            gn.translation = trans;
        }
        if (nodes[i].isMember("matrix")) {
            const Json::Value matrix_val = nodes[i]["matrix"];
            for (int j = 0; j < 4; ++j) {
                for (int k = 0; k < 4; ++k) {
                    gn.transform(k, j) = stod(matrix_val[j * 4 + k].asString());
                }
            }
        }
        if (nodes[i].isMember("skin")) {
            gn.skin = stoi(nodes[i]["skin"].asString());
        }
        if (nodes[i].isMember("children")) {
            const Json::Value children_nodes = nodes[i]["children"];
            int nodes_size = children_nodes.size();
            for (int j = 0; j < nodes_size; ++j) {
                int node_id = stoi(children_nodes[j].asString());
                gn.children.emplace_back(node_id);
            }
        }
        gltfNode.emplace_back(gn);
    }
    cout << "material begin" << endl;
    int materials_size = materials.size();
    for (int i = 0; i < materials_size; ++i) {
        GLTFMaterial gm;
        if (materials[i].isMember("doubleSided")) {
            if (materials[i]["doubleSided"].asString() == "true")
                gm.doubleSided = true;
            else
                gm.doubleSided = false;
        }
        if (materials[i].isMember("name")) {
            gm.name = materials[i]["name"].asString();
        }
        if (materials[i].isMember("normalTexture")) {
            const Json::Value norm_tex = materials[i]["normalTexture"];
            if (norm_tex.isMember("index"))
                gm.normalTexture.index = stoi(norm_tex["index"].asString());
            if (norm_tex.isMember("texCoord"))
                gm.normalTexture.texCoord =
                    stoi(norm_tex["texCoord"].asString());
            if (norm_tex.isMember("scale"))
                gm.normalTexture.scale = stof(norm_tex["scale"].asString());
        }
        if (materials[i].isMember("pbrMetallicRoughness")) {
            const Json::Value pbr_rough = materials[i]["pbrMetallicRoughness"];
            if (pbr_rough.isMember("baseColorTexture")) {
                const Json::Value base_color_tex =
                    pbr_rough["baseColorTexture"];
                if (base_color_tex.isMember("index"))
                    gm.pbrMetallicRoughness.baseColorTexture.index =
                        stoi(base_color_tex["index"].asString());
                if (base_color_tex.isMember("texCoord"))
                    gm.pbrMetallicRoughness.baseColorTexture.texCoord =
                        stoi(base_color_tex["texCoord"].asString());
            }
            if (pbr_rough.isMember("baseColorFactor")) {
                const Json::Value base_color_factor =
                    pbr_rough["baseColorFactor"];
                gm.pbrMetallicRoughness.baseColorFactor.x() =
                    stod(base_color_factor[0].asString());
                gm.pbrMetallicRoughness.baseColorFactor.y() =
                    stod(base_color_factor[1].asString());
                gm.pbrMetallicRoughness.baseColorFactor.z() =
                    stod(base_color_factor[2].asString());
                gm.pbrMetallicRoughness.baseColorFactor.w() =
                    stod(base_color_factor[3].asString());
            }
            if (pbr_rough.isMember("metallicFactor")) {
                gm.pbrMetallicRoughness.metallicFactor =
                    stod(pbr_rough["metallicFactor"].asString());
            }
            if (pbr_rough.isMember("roughnessFactor")) {
                gm.pbrMetallicRoughness.roughnessFactor =
                    stod(pbr_rough["roughnessFactor"].asString());
            }
            if (pbr_rough.isMember("metallicRoughnessTexture")) {
                const Json::Value mr_tex =
                    pbr_rough["metallicRoughnessTexture"];
                if (mr_tex.isMember("index"))
                    gm.pbrMetallicRoughness.metallicRoughnessTexture.index =
                        stoi(mr_tex["index"].asString());
                if (mr_tex.isMember("texCoord"))
                    gm.pbrMetallicRoughness.metallicRoughnessTexture.texCoord =
                        stoi(mr_tex["texCoord"].asString());
            }
        }
        if (materials[i].isMember("occlusionTexture")) {
            const Json::Value occ_tex = materials[i]["occlusionTexture"];
            if (occ_tex.isMember("index"))
                gm.occlusionTexture.index = stoi(occ_tex["index"].asString());
            if (occ_tex.isMember("texCoord"))
                gm.occlusionTexture.texCoord =
                    stoi(occ_tex["texCoord"].asString());
            if (occ_tex.isMember("strength"))
                gm.occlusionTexture.strength =
                    stof(occ_tex["strength"].asString());
        }
        if (materials[i].isMember("emissiveTexture")) {
            const Json::Value em_tex = materials[i]["emissiveTexture"];
            if (em_tex.isMember("index"))
                gm.emissiveTexture.index = stoi(em_tex["index"].asString());
            if (em_tex.isMember("texCoord"))
                gm.emissiveTexture.texCoord =
                    stoi(em_tex["texCoord"].asString());
        }
        if (materials[i].isMember("emissiveFactor")) {
            const Json::Value em_factor = materials[i]["emissiveFactor"];
            gm.emissiveFactor.x() = stof(em_factor[0].asString());
            gm.emissiveFactor.y() = stof(em_factor[1].asString());
            gm.emissiveFactor.z() = stof(em_factor[2].asString());
        }
        if (materials[i].isMember("alphaMode")) {
            string mode = materials[i]["alphaMode"].asString();
            if (mode == "OPAQUE")
                gm.alphaMode = OPAQUE;
            else if (mode == "MASK")
                gm.alphaMode = MASK;
            else if (mode == "BLEND")
                gm.alphaMode = BLEND;
        }
        if (materials[i].isMember("alphaCutoff"))
            gm.alphaCutoff = stof(materials[i]["alphaCutoff"].asString());
        gltfMaterial.emplace_back(gm);
    }
    int meshes_size = meshes.size();
    cout << "mesh begin " << endl;
    for (int i = 0; i < meshes_size; ++i) {
        GLTFMesh gm;
        if (meshes[i].isMember("name")) {
            // cout<<meshes[i]["name"].asString()<<endl;
            gm.name = meshes[i]["name"].asString();
        }
        if (meshes[i].isMember("primitives")) {
            const Json::Value primitive = meshes[i]["primitives"];
            int p_size = primitive.size();
            for (int j = 0; j < p_size; ++j) {
                Primitive pri;
                if (primitive[j].isMember("attributes")) {
                    const Json::Value attr = primitive[j]["attributes"];
                    if (attr.isMember("POSITION")) {
                        // cout<<attr["POSITION"].asString()<<endl;
                        pri.attributes.POSITION =
                            stoi(attr["POSITION"].asString());
                    }
                    if (attr.isMember("TANGENT")) {
                        pri.attributes.TANGENT =
                            stoi(attr["TANGENT"].asString());
                    }
                    if (attr.isMember("NORMAL")) {
                        // cout<<attr["NORMAL"].asString()<<endl;
                        pri.attributes.NORMAL = stoi(attr["NORMAL"].asString());
                    }
                    for (int j = 0; j < MAX_ATTR_NUM; ++j) {
                        string prefix = "TEXCOORD_";
                        string suffix = to_string(j);
                        string val_name = prefix + suffix;
                        if (attr.isMember(val_name)) {
                            // cout<<attr["TEXCOORD_0"].asString()<<endl;
                            pri.attributes.TEXCOORD.emplace_back(
                                stoi(attr[val_name].asString()));
                        }
                        prefix = "COLOR_";
                        val_name = prefix + suffix;
                        if (attr.isMember(val_name)) {
                            pri.attributes.COLOR.emplace_back(
                                stoi(attr[val_name].asString()));
                        }
                        prefix = "JOINTS_";
                        val_name = prefix + suffix;
                        if (attr.isMember(val_name)) {
                            pri.attributes.JOINTS.emplace_back(
                                stoi(attr[val_name].asString()));
                        }
                        prefix = "WEIGHTS_";
                        val_name = prefix + suffix;
                        if (attr.isMember(val_name)) {
                            pri.attributes.WEIGHTS.emplace_back(
                                stoi(attr[val_name].asString()));
                        }
                    }
                }
                if (primitive[j].isMember("indices")) {
                    // cout<<primitive[j]["indices"].asString()<<endl;
                    pri.indices = stoi(primitive[j]["indices"].asString());
                }
                if (primitive[j].isMember("material")) {
                    // cout<<primitive[j]["material"].asString()<<endl;
                    pri.material = stoi(primitive[j]["material"].asString());
                }
                gm.primitives.emplace_back(pri);
            }
        }
        if (meshes[i].isMember("weights")) {
            const Json::Value weights = meshes[i]["weights"];
            int weight_size = weights.size();
            for (int j = 0; j < weight_size; ++j) {
                gm.weights.emplace_back(stof(weights[j].asString()));
            }
        }
        gltfMesh.emplace_back(gm);
    }
    cout << "texture begin " << endl;
    int textures_size = textures.size();
    for (int i = 0; i < textures_size; ++i) {
        GLTFTexture gt;
        if (textures[i].isMember("sampler")) {
            // cout<<textures[i]["sampler"].asString()<<endl;
            gt.sampler = stoi(textures[i]["sampler"].asString());
        }
        if (textures[i].isMember("source")) {
            // cout<<textures[i]["source"].asString()<<endl;
            gt.source = stoi(textures[i]["source"].asString());
        }
        gltfTexture.emplace_back(gt);
    }
    int images_size = images.size();
    string file_path;
    size_t split_pos = filename.find_last_of('/');
    if (split_pos != string::npos) {
        file_path = filename.substr(0, split_pos + 1);
    }
    cout << "image begin" << endl;
    for (int i = 0; i < images_size; ++i) {
        GLTFImage gi;
        if (images[i].isMember("name")) {
            // cout<<images[i]["name"].asString()<<endl;
            gi.name = images[i]["name"].asString();
        }
        if (images[i].isMember("bufferView")) {
            // cout<<images[i]["bufferView"].asString()<<endl;
            gi.bufferView = stoi(images[i]["bufferView"].asString());
        }
        if (images[i].isMember("mimeType")) {
            string mt = images[i]["mimeType"].asString();
            if (mt == "image/png")
                gi.mimeType = IMAGE_PNG;
            else if (mt == "image/jpeg")
                gi.mimeType = IMAGE_JPEG;
        }
        if (images[i].isMember("uri")) {
            string image_path = file_path + images[i]["uri"].asString();
            gi.uri = image_path;
        }
        gltfImage.emplace_back(gi);
    }
    int accessors_size = accessors.size();
    cout << "accessor begin" << endl;
    for (int i = 0; i < accessors_size; ++i) {
        GLTFAccessor ga;
        if (accessors[i].isMember("bufferView")) {
            ga.bufferView = stoi(accessors[i]["bufferView"].asString());
        }
        if (accessors[i].isMember("byteOffset")) {
            ga.byteOffset = stoul(accessors[i]["byteOffset"].asString());
        }
        if (accessors[i].isMember("componentType")) {
            int ct = stoi(accessors[i]["componentType"].asString());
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
        if (accessors[i].isMember("count")) {
            ga.count = stoi(accessors[i]["count"].asString());
        }
        if (accessors[i].isMember("type")) {
            string data_type = accessors[i]["type"].asString();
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
        if (accessors[i].isMember("max")) {
            const Json::Value max_val = accessors[i]["max"];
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
                    max_vec(row, col) = stod(max_val[linear_index].asString());
                }
            }
            ga.max_value = max_vec;
        }
        if (accessors[i].isMember("min")) {
            const Json::Value min_val = accessors[i]["min"];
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
                    min_vec(row, col) = stod(min_val[linear_index].asString());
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
        if (bufferViews[i].isMember("buffer")) {
            gb.buffer = stoi(bufferViews[i]["buffer"].asString());
        }
        if (bufferViews[i].isMember("byteLength")) {
            gb.byteLength = stoul(bufferViews[i]["byteLength"].asString());
        }
        if (bufferViews[i].isMember("byteOffset")) {
            gb.byteOffset = stoul(bufferViews[i]["byteOffset"].asString());
        }
        if (bufferViews[i].isMember("byteStride")) {
            gb.byteStride = stoi(bufferViews[i]["byteStride"].asString());
        }
        gltfBufferView.emplace_back(gb);
    }
    cout << "sample begin" << endl;
    int samplers_size = samples.size();
    for (int i = 0; i < samplers_size; ++i) {
        GLTFSampler gs;
        if (samples[i].isMember("magFilter")) {
            pair<GLenum, GLuint> tex_param;
            tex_param.first = GL_TEXTURE_MAG_FILTER;
            int value = stoi(samples[i]["magFilter"].asString());
            if (value == 9728)
                tex_param.second = GL_NEAREST;
            else if (value == 9729)
                tex_param.second = GL_LINEAR;
            gs.texParams.emplace_back(tex_param);
        }
        if (samples[i].isMember("minFilter")) {
            pair<GLenum, GLuint> tex_param;
            tex_param.first = GL_TEXTURE_MIN_FILTER;
            int value = stoi(samples[i]["minFilter"].asString());
            if (value == 9728)
                tex_param.second = GL_NEAREST;
            else if (value == 9729)
                tex_param.second = GL_LINEAR;
            else if (value == 9984)
                tex_param.second = GL_NEAREST_MIPMAP_NEAREST;
            else if (value == 9985)
                tex_param.second = GL_LINEAR_MIPMAP_NEAREST;
            else if (value == 9986)
                tex_param.second = GL_NEAREST_MIPMAP_LINEAR;
            else if (value == 9987)
                tex_param.second = GL_LINEAR_MIPMAP_LINEAR;
            gs.texParams.emplace_back(tex_param);
        }
        gltfSampler.emplace_back(gs);
    }
    cout << "skin begin" << endl;
    int skins_size = skins.size();
    for (int i = 0; i < skins_size; ++i) {
        GLTFSkin gs;
        if (skins[i].isMember("inverseBindMatrices")) {
            gs.inverseBindMatrices =
                stoi(skins[i]["inverseBindMatrices"].asString());
        }
        if (skins[i].isMember("joints")) {
            const Json::Value joints = skins[i]["joints"];
            int joints_size = joints.size();
            for (int j = 0; j < joints_size; ++j) {
                gs.joints.emplace_back(stoi(joints[j].asString()));
            }
        }
        if (skins[i].isMember("skeleton")) {
            gs.skeleton = stoi(skins[i]["skeleton"].asString());
        }
        gltfSkin.emplace_back(gs);
    }
    cout << "animation begin" << endl;
    int animations_size = animations.size();
    for (int i = 0; i < animations_size; ++i) {
        GLTFAnimation ga;
        if (animations[i].isMember("channels")) {
            const Json::Value channels = animations[i]["channels"];
            int channels_size = channels.size();

            for (int j = 0; j < channels_size; ++j) {
                AnimationChannel ac;
                if (channels[j].isMember("sampler")) {
                    ac.sampler = stoi(channels[j]["sampler"].asString());
                }
                if (channels[j].isMember("target")) {
                    if (channels[j]["target"].isMember("node")) {
                        ac.node =
                            stoi(channels[j]["target"]["node"].asString());
                    }
                    if (channels[j]["target"].isMember("path")) {
                        ac.path = channels[j]["target"]["path"].asString();
                    }
                }
                ga.channels.emplace_back(ac);
            }
        }
        if (animations[i].isMember("samplers")) {
            const Json::Value samplers = animations[i]["samplers"];
            int samplers_size = samplers.size();
            for (int j = 0; j < samplers_size; ++j) {
                AnimationSampler as;
                if (samplers[j].isMember("input")) {
                    as.input = stoi(samplers[j]["input"].asString());
                }
                if (samplers[j].isMember("output")) {
                    as.output = stoi(samplers[j]["output"].asString());
                }
                as.interpolation = LINEAR;
                if (samplers[j].isMember("interpolation")) {
                    string interpolation =
                        samplers[j]["interpolation"].asString();
                    if (interpolation == "LINEAR")
                        as.interpolation = LINEAR;
                    else if (interpolation == "CUBICSPLINE")
                        as.interpolation = CUBICSPLINE;
                    else if (interpolation == "STEP")
                        as.interpolation = STEP;
                }
                ga.samplers.emplace_back(as);
            }
        }
        gltfAnimation.emplace_back(ga);
    }
    int buffers_size = buffers.size();
    Base64 decoder;
    cout << "buffer begin" << endl;
    for (int i = 0; i < buffers_size; ++i) {
        unique_ptr<vector<uint8_t>> buffer_data(new vector<uint8_t>());
        if (buffers[i].isMember("byteLength")) {
            // cout << buffers[i]["byteLength"].asString() << endl;
        }
        if (buffers[i].isMember("uri")) {
            string raw_data = buffers[i]["uri"].asString();
            if (raw_data.find(".bin") != string::npos) {
                string bin_file = file_path + raw_data;
                ifstream bin(bin_file, ios::in | ios::binary);
                if (!bin.is_open()) {
                    cerr << "no data" << endl;
                    return;
                }
                char ch;
                while (bin.read(&ch, 1)) {
                    buffer_data->emplace_back(ch);
                }
                bin.close();
            }
            size_t pos = raw_data.find("base64");
            if (pos != string::npos) {
                string enc_text = raw_data.substr(pos + 7);
                buffer_data = decoder.decode(enc_text);
            }
        }
        gltfBufferData.emplace_back(std::move(buffer_data));
        // cout<< "dec=" << buffer_data->size() << endl;
    }
}

void GLTF::loadGLTF(std::string &filename) {
    fstream gltf(filename);
    if (!gltf.is_open()) {
        cerr << "gltf file not found!" << endl;
        return;
    }
    gltf.read((char *)&header, sizeof(GLTFHeader));
    if (header.magic == GLTF_MAGIC_NUMBER) {
        parserBinaryFormat(filename, gltf);
        return;
    } else {
        gltf.seekg(0, ios::beg);
    }
    Json::Value root;
    Json::Reader reader;
    bool parsingSuccessful = reader.parse(gltf, root);

    if (!parsingSuccessful) {
        cout << "Error parsing the string" << endl;
        return;
    }
    gltf.close();
    jsonParser(filename, root);
}

void GLTF::fillPositionData(int pos_idx, std::shared_ptr<PolygonMesh> &obj, int primitive_id) {
    int pos_buffer_view = gltfAccessor[pos_idx].bufferView;
    int pos_buffer = gltfBufferView[pos_buffer_view].buffer;
    int pos_byte_stride = gltfBufferView[pos_buffer_view].byteStride;
    size_t pos_offset = gltfAccessor[pos_idx].byteOffset +
                        gltfBufferView[pos_buffer_view].byteOffset;
    assert(gltfAccessor[pos_idx].componentType == FLOAT);

    std::string mesh_group_name = "MeshGroup" + std::to_string(primitive_id);

    float *pos_data = reinterpret_cast<float *>(
        gltfBufferData[pos_buffer]->data() + pos_offset);
    int vert_idx = 0;
    cout << "pos stride=" << pos_byte_stride << endl;
    int stride = 3;
    if (pos_byte_stride != -1)
        stride = pos_byte_stride / sizeof(float);
    for (int l = 0; l < gltfAccessor[pos_idx].count; ++l) {
        assert(gltfAccessor[pos_idx].type == VEC3);
        Vector3f position(pos_data[0], pos_data[1], pos_data[2]);
        obj->addVertex(vert_idx++, position, mesh_group_name);
        pos_data += stride;
    }
    cout << "total vert=" << vert_idx << endl;
}

void GLTF::fillFaceIndex(int indices_idx, std::shared_ptr<PolygonMesh> &obj, int primitive_id) {
    int indices_buffer_view = gltfAccessor[indices_idx].bufferView;
    int indices_buffer = gltfBufferView[indices_buffer_view].buffer;
    int indices_byte_stride = gltfBufferView[indices_buffer_view].byteStride;
    size_t indices_offset = gltfAccessor[indices_idx].byteOffset +
                            gltfBufferView[indices_buffer_view].byteOffset;
    std::string mesh_group_name = "MeshGroup" + std::to_string(primitive_id);

    cout << "face stride=" << indices_byte_stride
         << ",acc off=" << gltfAccessor[indices_idx].byteOffset << endl;
    int stride = 3;
    if (gltfAccessor[indices_idx].componentType == UNSIGNED_SHORT) {
        unsigned short *indices_data = reinterpret_cast<unsigned short *>(
            gltfBufferData[indices_buffer]->data() + indices_offset);
        int face_idx = 0;
        if (indices_byte_stride != -1)
            stride = indices_byte_stride / sizeof(unsigned short);
        for (int l = 0; l < gltfAccessor[indices_idx].count; l += 3) {
            if (gltfAccessor[indices_idx].type == SCALAR) {
                vector<int> vert(3, 0);
                vert[0] = indices_data[0];
                vert[1] = indices_data[1];
                vert[2] = indices_data[2];
                if (obj->addFace(face_idx, vert, mesh_group_name) == VERNON_SUCCESS) {
                    ++face_idx;
                }
                indices_data += stride;
            }
        }
    } else if (gltfAccessor[indices_idx].componentType == UNSIGNED_INT) {
        unsigned int *indices_data = reinterpret_cast<unsigned int *>(
            gltfBufferData[indices_buffer]->data() + indices_offset);
        cout << "size=" << gltfBufferView[indices_buffer_view].byteLength
             << ",off=" << indices_offset << endl;
        int face_idx = 0;
        if (indices_byte_stride != -1)
            stride = indices_byte_stride / sizeof(unsigned int);
        for (int l = 0; l < gltfAccessor[indices_idx].count; l += 3) {
            if (gltfAccessor[indices_idx].type == SCALAR) {
                vector<int> vert(3, 0);
                vert[0] = indices_data[0];
                vert[1] = indices_data[1];
                vert[2] = indices_data[2];
                // cout<<vert[0]<<" "<<vert[1]<<" "<<vert[2]<<endl;
                if (obj->addFace(face_idx, vert, mesh_group_name) == VERNON_SUCCESS)  {
                    ++face_idx;
                }
                indices_data += stride;
            } else {
                cout << "not scalar" << endl;
            }
        }
    } else {
        cout << "unsupported type" << endl;
    }
}

void GLTF::fillTexCoordData(vector<int> &tex_indices, std::shared_ptr<PolygonMesh> &obj) {
    if (!tex_indices.size())
        return;
    for (auto &tex_idx : tex_indices) {
        int tex_buffer_view = gltfAccessor[tex_idx].bufferView;
        int tex_buffer = gltfBufferView[tex_buffer_view].buffer;
        int tex_byte_stride = gltfBufferView[tex_buffer_view].byteStride;
        size_t tex_offset = gltfAccessor[tex_idx].byteOffset +
                            gltfBufferView[tex_buffer_view].byteOffset;
        assert(gltfAccessor[tex_idx].componentType == FLOAT);
        float *tex_data = reinterpret_cast<float *>(
            gltfBufferData[tex_buffer]->data() + tex_offset);
        int vert_idx = 0;
        int stride = 2;
        if (tex_byte_stride != -1)
            stride = tex_byte_stride / sizeof(float);
        for (int l = 0; l < gltfAccessor[tex_idx].count; ++l) {
            if (gltfAccessor[tex_idx].type == VEC2) {
                Vector2f tex(tex_data[0], tex_data[1]);
                obj->setVertexTextureCoord(vert_idx++, tex);
                tex_data += stride;
            }
        }
    }
}

void GLTF::fillNormalData(int norm_idx, std::shared_ptr<PolygonMesh> &obj) {
    if (norm_idx == -1)
        return;
    int norm_buffer_view = gltfAccessor[norm_idx].bufferView;
    int norm_buffer = gltfBufferView[norm_buffer_view].buffer;
    int norm_byte_stride = gltfBufferView[norm_buffer_view].byteStride;
    size_t norm_offset = gltfAccessor[norm_idx].byteOffset +
                         gltfBufferView[norm_buffer_view].byteOffset;
    assert(gltfAccessor[norm_idx].componentType == FLOAT);
    float *norm_data = reinterpret_cast<float *>(
        gltfBufferData[norm_buffer]->data() + norm_offset);
    int vert_idx = 0;
    int stride = 3;
    if (norm_byte_stride != -1)
        stride = norm_byte_stride / sizeof(float);
    for (int l = 0; l < gltfAccessor[norm_idx].count; ++l) {
        if (gltfAccessor[norm_idx].type == VEC3) {
            Vector3f norm(norm_data[0], norm_data[1], norm_data[2]);
            obj->setVertexNormal(vert_idx++, norm);
            norm_data += stride;
        }
    }
}

void GLTF::fillJointData(vector<int> &joint_indices, int skin_idx,
                         std::shared_ptr<PolygonMesh> &obj) {
    if (!joint_indices.size())
        return;
    for (auto &joint_idx : joint_indices) {
        int joint_buffer_view = gltfAccessor[joint_idx].bufferView;
        int joint_buffer = gltfBufferView[joint_buffer_view].buffer;
        int joint_byte_stride = gltfBufferView[joint_buffer_view].byteStride;
        size_t joint_offset = gltfAccessor[joint_idx].byteOffset +
                              gltfBufferView[joint_buffer_view].byteOffset;
        if (gltfAccessor[joint_idx].componentType == UNSIGNED_SHORT) {
            unsigned short *joint_data = reinterpret_cast<unsigned short *>(
                gltfBufferData[joint_buffer]->data() + joint_offset);
            int vert_idx = 0;
            for (int l = 0; l < gltfAccessor[joint_idx].count; ++l) {
                vector<int> joint;
                int stride = 0;
                if (gltfAccessor[joint_idx].type == SCALAR) {
                    joint.emplace_back(joint_data[0]);
                    stride = 1;
                } else if (gltfAccessor[joint_idx].type == VEC2) {
                    joint.emplace_back(joint_data[0]);
                    joint.emplace_back(joint_data[1]);
                    stride = 2;
                } else if (gltfAccessor[joint_idx].type == VEC3) {
                    joint.emplace_back(joint_data[0]);
                    joint.emplace_back(joint_data[1]);
                    joint.emplace_back(joint_data[2]);
                    stride = 3;
                } else if (gltfAccessor[joint_idx].type == VEC4) {
                    joint.emplace_back(joint_data[0]);
                    joint.emplace_back(joint_data[1]);
                    joint.emplace_back(joint_data[2]);
                    joint.emplace_back(joint_data[3]);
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
                obj->setVertexJoint(vert_idx++, mesh_joint);
            }
        } else {
            cout << "joint type=" << gltfAccessor[joint_idx].componentType
                 << endl;
        }
    }
}

void GLTF::fillWeightData(vector<int> &weight_indices, std::shared_ptr<PolygonMesh> &obj) {
    if (!weight_indices.size())
        return;
    for (auto &weight_idx : weight_indices) {
        int weight_buffer_view = gltfAccessor[weight_idx].bufferView;
        int weight_buffer = gltfBufferView[weight_buffer_view].buffer;
        int weight_stride = gltfBufferView[weight_buffer_view].byteStride;
        size_t weight_offset = gltfAccessor[weight_idx].byteOffset +
                               gltfBufferView[weight_buffer_view].byteOffset;
        if (gltfAccessor[weight_idx].componentType == FLOAT) {
            float *weight_data = reinterpret_cast<float *>(
                gltfBufferData[weight_buffer]->data() + weight_offset);
            int vert_idx = 0;
            for (int l = 0; l < gltfAccessor[weight_idx].count; ++l) {
                vector<float> weights;
                int stride = 0;
                if (gltfAccessor[weight_idx].type == SCALAR) {
                    weights.emplace_back(weight_data[0]);
                    stride = 1;
                } else if (gltfAccessor[weight_idx].type == VEC2) {
                    weights.emplace_back(weight_data[0]);
                    weights.emplace_back(weight_data[1]);
                    stride = 2;
                } else if (gltfAccessor[weight_idx].type == VEC3) {
                    weights.emplace_back(weight_data[0]);
                    weights.emplace_back(weight_data[1]);
                    weights.emplace_back(weight_data[2]);
                    stride = 3;
                } else if (gltfAccessor[weight_idx].type == VEC4) {
                    weights.emplace_back(weight_data[0]);
                    weights.emplace_back(weight_data[1]);
                    weights.emplace_back(weight_data[2]);
                    weights.emplace_back(weight_data[3]);
                    stride = 4;
                } else {
                    cout << "unexpcted type" << endl;
                }
                if (weight_stride != -1)
                    stride = weight_stride / sizeof(float);
                weight_data += stride;
                obj->setVertexWeight(vert_idx++, weights);
            }
        } else {
            cout << "weight type=" << gltfAccessor[weight_idx].componentType
                 << endl;
        }
    }
}

void GLTF::fillSkinData(int skin_idx) {
    if (skin_idx == -1)
        return;
    int invBindMatrices_idx = gltfSkin[skin_idx].inverseBindMatrices;
    int invBindMatrices_buffer_view =
        gltfAccessor[invBindMatrices_idx].bufferView;
    int invBindMatrices_buffer =
        gltfBufferView[invBindMatrices_buffer_view].buffer;
    int invBindMatrices_stride =
        gltfBufferView[invBindMatrices_buffer_view].byteStride;
    size_t invBindMatrices_offset =
        gltfAccessor[invBindMatrices_idx].byteOffset +
        gltfBufferView[invBindMatrices_buffer_view].byteOffset;
    assert(gltfAccessor[invBindMatrices_idx].componentType == FLOAT);
    float *invBindMatrices_data = reinterpret_cast<float *>(
        gltfBufferData[invBindMatrices_buffer]->data() +
        invBindMatrices_offset);
    vector<glm::mat4> invBindMatrices;
    int stride = 16;
    if (invBindMatrices_stride != -1)
        stride = invBindMatrices_stride / sizeof(float);
    for (int l = 0; l < gltfAccessor[invBindMatrices_idx].count; ++l) {
        if (gltfAccessor[invBindMatrices_idx].type == MAT4) {
            glm::mat4 invBindMatrix;
            for (int i = 0; i < 4; ++i) {
                for (int j = 0; j < 4; ++j) {
                    invBindMatrix[i][j] = invBindMatrices_data[i * 4 + j];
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
        joints[gltfSkin[skin_idx].joints[i]]->invBindMatrix =
            invBindMatrices[i];
        joints[gltfSkin[skin_idx].joints[i]]->bindMatrix =
            glm::inverse(invBindMatrices[i]);
    }
    if (root_node != -1)
        skeleton->set_skeleton(joints[root_node]);
}

void GLTF::fillAnimationSamperInputData(int input_idx, KeyFrame &keyFrame) {
    int input_buffer_view = gltfAccessor[input_idx].bufferView;
    int input_buffer = gltfBufferView[input_buffer_view].buffer;
    int input_byte_stride = gltfBufferView[input_buffer_view].byteStride;
    size_t input_offset = gltfAccessor[input_idx].byteOffset +
                          gltfBufferView[input_buffer_view].byteOffset;
    // cout << "input type=" << gltfAccessor[input_idx].componentType << " "
    //     << gltfAccessor[input_idx].type << endl;
    assert(gltfAccessor[input_idx].componentType == FLOAT);
    int stride = 1;
    if (input_byte_stride != -1)
        stride = input_byte_stride / sizeof(float);
    float *input_data = reinterpret_cast<float *>(
        gltfBufferData[input_buffer]->data() + input_offset);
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
    size_t output_offset = gltfAccessor[output_idx].byteOffset +
                           gltfBufferView[output_buffer_view].byteOffset;
    // cout << "output type=" << gltfAccessor[output_idx].componentType << " "
    //     << gltfAccessor[output_idx].type << endl;
    assert(gltfAccessor[output_idx].componentType == FLOAT);

    float *output_data = reinterpret_cast<float *>(
        gltfBufferData[output_buffer]->data() + output_offset);
    keyFrame.transform.resize(gltfAccessor[output_idx].count);
    for (int l = 0; l < gltfAccessor[output_idx].count; ++l) {
        int stride = 0;
        if (gltfAccessor[output_idx].type == VEC3) {
            Vector3f output_frame(output_data[0], output_data[1],
                                  output_data[2]);
            keyFrame.transform[l] = output_frame;
            stride = 3;
        } else if (gltfAccessor[output_idx].type == VEC4) {
            Vector4f output_frame(output_data[0], output_data[1],
                                  output_data[2], output_data[3]);
            keyFrame.transform[l] = output_frame;
            stride = 4;
        }
        // cout<<"trans="<<keyFrame.transform[l]<<endl;
        if (output_byte_stride != -1)
            stride = output_byte_stride / sizeof(float);
        output_data += stride;
    }
}

void GLTF::recursiveGLTFNodeHandle(Scene *sc, GLTFNode &node,
                                   glm::mat4 &parent_trans) {
    int node_size = node.children.size();
    Matrix3d rot = node.rotation.toRotationMatrix();
    // cout<<"rot="<<rot<<endl;
    glm::mat4 scale(1.0);
    glm::mat4 translation(1.0);
    glm::mat4 rotation(1.0);
    scale = glm::scale(
        scale, glm::vec3(node.scale.x(), node.scale.y(), node.scale.z()));
    translation = glm::translate(translation, glm::vec3(node.translation.x(),
                                                        node.translation.y(),
                                                        node.translation.z()));
    // cout<<"trans="<<node.translation<<endl;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            rotation[i][j] = rot(j, i);
        }
    }
    glm::mat4 transform(1.0);
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            transform[i][j] = node.transform(j, i);
        }
    }
    // cout<<"trans="<<node.transform<<endl;
    // parent_trans * transform
    transform = parent_trans * transform * translation * rotation * scale;
    if (!node_size) {
        if (node.mesh_index != -1) {
            shared_ptr<PolygonMesh> obj = make_shared<PolygonMesh>();
            int mesh_idx = node.mesh_index;
            int skin_idx = node.skin;
            fillSkinData(skin_idx);
            for (size_t k = 0; k < gltfMesh[mesh_idx].primitives.size(); ++k) {
                int pos_idx =
                    gltfMesh[mesh_idx].primitives[k].attributes.POSITION;
                int norm_idx =
                    gltfMesh[mesh_idx].primitives[k].attributes.NORMAL;

                int indices_idx = gltfMesh[mesh_idx].primitives[k].indices;
                int material_idx = gltfMesh[mesh_idx].primitives[k].material;
                // position data fill
                cout << "pos data" << endl;
                fillPositionData(pos_idx, obj, k);
                // face index fill
                cout << "face data"
                     << ", index=" << indices_idx << endl;
                fillFaceIndex(indices_idx, obj, k);
                // tex coord data fill
                cout << "tex data" << endl;
                fillTexCoordData(
                    gltfMesh[mesh_idx].primitives[k].attributes.TEXCOORD, obj);
                // normal data fill
                cout << "normal data" << endl;
                fillNormalData(norm_idx, obj);
                cout << "joint data" << endl;
                fillJointData(
                    gltfMesh[mesh_idx].primitives[k].attributes.JOINTS,
                    skin_idx, obj);
                cout << "weight data" << endl;
                fillWeightData(
                    gltfMesh[mesh_idx].primitives[k].attributes.WEIGHTS, obj);
                // material data fill
                cout << "material data" << endl;
                if (material_idx != -1) {
                    int norm_tex_id =
                        gltfMaterial[material_idx].normalTexture.index;
                    int base_color_id =
                        gltfMaterial[material_idx]
                            .pbrMetallicRoughness.baseColorTexture.index;
                    int emissive_tex_id =
                        gltfMaterial[material_idx].emissiveTexture.index;
                    int occlusion_tex_id =
                        gltfMaterial[material_idx].occlusionTexture.index;
                    shared_ptr<PBRMaterial> pbr_material = make_shared<PBRMaterial>(
                                            gltfMaterial[material_idx].pbrMetallicRoughness.roughnessFactor,
                                            gltfMaterial[material_idx].pbrMetallicRoughness.metallicFactor);
                    pbr_material->base_color_factor = gltfMaterial[material_idx].pbrMetallicRoughness.baseColorFactor;
                    pbr_material->emissive_factor = gltfMaterial[material_idx].emissiveFactor;

                    if (norm_tex_id == -1) {
                        Vector3f default_normal(0.5, 0.5, 1.0);
                        pbr_material->normTextureId =
                            texture.createTexture(default_normal);
                    } else {
                        int normSampler = gltfTexture[norm_tex_id].sampler;

                        int source = gltfTexture[norm_tex_id].source;
                        int image_buffer_view = gltfImage[source].bufferView;
                        if (image_buffer_view != -1) {
                            int image_buffer =
                                gltfBufferView[image_buffer_view].buffer;
                            size_t image_bytes =
                                gltfBufferView[image_buffer_view].byteLength;
                            size_t image_offset =
                                gltfBufferView[image_buffer_view].byteOffset;
                            uint8_t *image_data = reinterpret_cast<uint8_t *>(
                                gltfBufferData[image_buffer]->data() +
                                image_offset);
                            pbr_material->normTextureId =
                                texture.loadTexture(
                                    image_data, image_bytes, IMAGE_JPEG,
                                    gltfSampler[normSampler].texParams);
                        } else if (gltfImage[source].uri.size()) {
                            pbr_material->normTextureId =
                                texture.loadTexture(
                                    gltfImage[source].uri,
                                    gltfSampler[normSampler].texParams);
                        }
                    }
                    if (base_color_id == -1) {
                        Vector3f kd(0.7216, 0.451, 0.2);
                        pbr_material->diffuseTextureId =
                            texture.createTexture(kd);
                    } else {
                        int diffuseSampler = gltfTexture[base_color_id].sampler;

                        int source = gltfTexture[base_color_id].source;
                        int image_buffer_view = gltfImage[source].bufferView;
                        if (image_buffer_view != -1) {
                            int image_buffer =
                                gltfBufferView[image_buffer_view].buffer;
                            size_t image_bytes =
                                gltfBufferView[image_buffer_view].byteLength;
                            size_t image_offset =
                                gltfBufferView[image_buffer_view].byteOffset;
                            uint8_t *image_data = reinterpret_cast<uint8_t *>(
                                gltfBufferData[image_buffer]->data() +
                                image_offset);
                            pbr_material->diffuseTextureId =
                                texture.loadTexture(
                                    image_data, image_bytes, IMAGE_JPEG,
                                    gltfSampler[diffuseSampler].texParams);
                        } else if (gltfImage[source].uri.size()) {
                            pbr_material->diffuseTextureId =
                                texture.loadTexture(
                                    gltfImage[source].uri,
                                    gltfSampler[diffuseSampler].texParams);
                        }
                    }
                    if (emissive_tex_id == -1) {
                        Vector3f em(0.0, 0.0, 0.0);
                        pbr_material->emissiveTextureId =
                            texture.createTexture(em);
                    } else {
                        int emissiveSampler =
                            gltfTexture[emissive_tex_id].sampler;

                        int source = gltfTexture[emissive_tex_id].source;
                        int image_buffer_view = gltfImage[source].bufferView;
                        if (image_buffer_view != -1) {
                            int image_buffer =
                                gltfBufferView[image_buffer_view].buffer;
                            size_t image_bytes =
                                gltfBufferView[image_buffer_view].byteLength;
                            size_t image_offset =
                                gltfBufferView[image_buffer_view].byteOffset;
                            uint8_t *image_data = reinterpret_cast<uint8_t *>(
                                gltfBufferData[image_buffer]->data() +
                                image_offset);
                            pbr_material->emissiveTextureId =
                                texture.loadTexture(
                                    image_data, image_bytes, IMAGE_JPEG,
                                    gltfSampler[emissiveSampler].texParams);
                        } else if (gltfImage[source].uri.size()) {
                            pbr_material->emissiveTextureId =
                                texture.loadTexture(
                                    gltfImage[source].uri,
                                    gltfSampler[emissiveSampler].texParams);
                        }
                    }
                    if (occlusion_tex_id == -1) {
                        Vector3f oc(0.0, 0.0, 0.0);
                        pbr_material->occlusionTextureId =
                            texture.createTexture(oc);
                    } else {
                       pbr_material->strength =
                            gltfMaterial[material_idx]
                                .occlusionTexture.strength;
                        int occlusionSampler =
                            gltfTexture[occlusion_tex_id].sampler;

                        int source = gltfTexture[occlusion_tex_id].source;
                        int image_buffer_view = gltfImage[source].bufferView;
                        if (image_buffer_view != -1) {
                            int image_buffer =
                                gltfBufferView[image_buffer_view].buffer;
                            size_t image_bytes =
                                gltfBufferView[image_buffer_view].byteLength;
                            size_t image_offset =
                                gltfBufferView[image_buffer_view].byteOffset;
                            uint8_t *image_data = reinterpret_cast<uint8_t *>(
                                gltfBufferData[image_buffer]->data() +
                                image_offset);
                            pbr_material->occlusionTextureId =
                                texture.loadTexture(
                                    image_data, image_bytes, IMAGE_JPEG,
                                    gltfSampler[occlusionSampler].texParams);
                        } else if (gltfImage[source].uri.size()) {
                            pbr_material->occlusionTextureId =
                                texture.loadTexture(
                                    gltfImage[source].uri,
                                    gltfSampler[occlusionSampler].texParams);
                        }
                    }
                    std::string mesh_group_name = "MeshGroup" + std::to_string(k);
                    obj->applyMaterial(pbr_material, mesh_group_name);
                }
            }
            obj->meshFinalized();
            obj->setTransform(transform);
            sc->AddObject(obj);
        }
    } else {
        for (int i = 0; i < node_size; ++i) {
            int node_idx = node.children[i];
            // cout<<"node idx="<<node_idx<<endl;
            recursiveGLTFNodeHandle(sc, gltfNode[node_idx], transform);
        }
    }
}

void GLTF::recursiveBuildSkeleton(std::vector<Joint *> &children,
                                  int node_index, GLTFNode &node,
                                  glm::mat4 &parent_trans) {
    int node_size = node.children.size();
    Matrix3d rot = node.rotation.toRotationMatrix();
    // cout<<"rot="<<rot<<endl;
    glm::mat4 scale(1.0);
    glm::mat4 translation(1.0);
    glm::mat4 rotation(1.0);
    scale = glm::scale(
        scale, glm::vec3(node.scale.x(), node.scale.y(), node.scale.z()));
    translation = glm::translate(translation, glm::vec3(node.translation.x(),
                                                        node.translation.y(),
                                                        node.translation.z()));
    // cout<<"trans="<<node.translation<<endl;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            rotation[i][j] = rot(j, i);
        }
    }
    glm::mat4 transform(1.0);
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            transform[i][j] = node.transform(j, i);
        }
    }
    glm::mat4 tmp = transform * translation * rotation * scale;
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

void GLTF::addToScene(Scene *sc) {
    for (size_t i = 0; i < gltfScene.size(); ++i) {
        // build skeleton hierarchy
        glm::mat4 identity(1.0);
        Joint *root_node = new Joint(-1, identity);
        skeleton.reset(new Skeleton(root_node));
        std::vector<Joint *> children;
        for (size_t j = 0; j < gltfScene[i].nodes_index.size(); ++j) {
            int node_idx = gltfScene[i].nodes_index[j];
            glm::mat4 transform(1.0);
            recursiveBuildSkeleton(children, node_idx, gltfNode[node_idx],
                                   transform);
        }
        // cout<<"chilren size="<<children.size()<<",ref
        // value="<<gltfScene[i].nodes_index.size()<<endl;
        skeleton->insertChildrenJoints(skeleton->root, children);
        gltfSkeleton.emplace_back(std::move(skeleton));
        gltfJoint.emplace_back(joints);

        for (size_t j = 0; j < gltfScene[i].nodes_index.size(); ++j) {
            int node_idx = gltfScene[i].nodes_index[j];
            glm::mat4 transform(1.0);
            recursiveGLTFNodeHandle(sc, gltfNode[node_idx], transform);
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
                gltfKeyFrame[sampler_idx].type = TRANSLATION;
            } else if (path == "scale") {
                gltfKeyFrame[sampler_idx].type = SCALE;
            } else if (path == "rotation") {
                gltfKeyFrame[sampler_idx].type = ROTATION;
            }
            //            int k = timestamp.size();
            //            for(int dd = 0; dd < k; ++dd) {
            //                cout<<"time stamp="<<timestamp[dd]<<endl;
            //                cout<<"transform="<<gltfKeyFrame[sampler_idx].transform[dd]<<endl;
            //            }
        }
    }
    unique_ptr<SkinAnimation> animation(new SkinAnimation());
    animation->loadSkeleton(gltfSkeleton);
    animation->loadSkinAnimation(gltfKeyFrame, gltfJoint);
    sc->loadGLTFAnimation(animation);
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
    for (auto &bd : gltfBufferData)
        bd.reset();
    gltfBufferData.clear();
    // sc->AddObject();
}

}
