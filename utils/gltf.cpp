#include "gltf.h"
#include <iostream>
using namespace std;
using namespace Eigen;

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
}

GLTFNode::GLTFNode(const GLTFNode &sn) {
    name = sn.name;
    rotation = sn.rotation;
    scale = sn.scale;
    translation = sn.translation;
    children = sn.children;
    mesh_index = sn.mesh_index;
}

GLTFNode &GLTFNode::operator=(const GLTFNode &sn) {
    name = sn.name;
    rotation = sn.rotation;
    scale = sn.scale;
    translation = sn.translation;
    children = sn.children;
    mesh_index = sn.mesh_index;
    return *this;
}

PBRMetallicRoughness::PBRMetallicRoughness() {}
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

GLTFMaterial::GLTFMaterial() {}
GLTFMaterial::GLTFMaterial(const GLTFMaterial &gm) {
    doubleSided = gm.doubleSided;
    name = gm.name;
    normalTexture = gm.normalTexture;
    pbrMetallicRoughness = gm.pbrMetallicRoughness;
}

GLTFMaterial &GLTFMaterial::operator=(const GLTFMaterial &gm) {
    doubleSided = gm.doubleSided;
    name = gm.name;
    normalTexture = gm.normalTexture;
    pbrMetallicRoughness = gm.pbrMetallicRoughness;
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
    type = ga.type;
}

GLTFAccessor &GLTFAccessor::operator=(const GLTFAccessor &ga) {
    bufferView = ga.bufferView;
    componentType = ga.componentType;
    count = ga.count;
    max_value = ga.max_value;
    min_value = ga.min_value;
    type = ga.type;
    return *this;
}

GLTFSampler::GLTFSampler() { texParams.reserve(2); }

GLTFSampler::GLTFSampler(const GLTFSampler &gs) { texParams = gs.texParams; }

GLTFSampler &GLTFSampler::operator=(const GLTFSampler &gs) {
    texParams = gs.texParams;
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
            // cout << materials[i]["name"].asString() << endl;
            gm.name = materials[i]["name"].asString();
        }
        if (materials[i].isMember("normalTexture")) {
            const Json::Value norm_tex = materials[i]["normalTexture"];
            if (norm_tex.isMember("index"))
                gm.normalTexture.index = stoi(norm_tex["index"].asString());
        }
        if (materials[i].isMember("pbrMetallicRoughness")) {
            const Json::Value pbr_rough = materials[i]["pbrMetallicRoughness"];
            if (pbr_rough.isMember("baseColorTexture")) {
                const Json::Value base_color_tex =
                    pbr_rough["baseColorTexture"];
                if (base_color_tex.isMember("index"))
                    gm.pbrMetallicRoughness.baseColorTexture.index =
                        stoi(base_color_tex["index"].asString());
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
        }
        gltfMaterial.emplace_back(gm);
    }
    int meshes_size = meshes.size();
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
                    if (attr.isMember("NORMAL")) {
                        // cout<<attr["NORMAL"].asString()<<endl;
                        pri.attributes.NORMAL = stoi(attr["NORMAL"].asString());
                    }
                    if (attr.isMember("TEXCOORD_0")) {
                        // cout<<attr["TEXCOORD_0"].asString()<<endl;
                        pri.attributes.TEXCOORD_0 =
                            stoi(attr["TEXCOORD_0"].asString());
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
        gltfMesh.emplace_back(gm);
    }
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
    for (int i = 0; i < accessors_size; ++i) {
        GLTFAccessor ga;
        if (accessors[i].isMember("bufferView")) {
            ga.bufferView = stoi(accessors[i]["bufferView"].asString());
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
        if (accessors[i].isMember("max")) {
            const Json::Value max_val = accessors[i]["max"];
            Vector3d max_vec;
            max_vec.x() = stod(max_val[0].asString());
            max_vec.y() = stod(max_val[1].asString());
            max_vec.z() = stod(max_val[2].asString());
            ga.max_value = max_vec;
        }
        if (accessors[i].isMember("min")) {
            const Json::Value min_val = accessors[i]["min"];
            Vector3d min_vec;
            min_vec.x() = stod(min_val[0].asString());
            min_vec.y() = stod(min_val[1].asString());
            min_vec.z() = stod(min_val[2].asString());
            ga.min_value = min_vec;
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
        gltfAccessor.emplace_back(ga);
    }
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
        gltfBufferView.emplace_back(gb);
    }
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
    int buffers_size = buffers.size();
    Base64 decoder;
    // cout<<"buffer size=" << buffers_size<<endl;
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

void GLTF::recursiveGLTFNodeHandle(Scene *sc, GLTFNode &node) {
    int node_size = node.children.size();
    if (!node_size) {
        if (node.mesh_index != -1) {
            Triangle *obj = new Triangle();
            int mesh_idx = node.mesh_index;
            for (size_t k = 0; k < gltfMesh[mesh_idx].primitives.size(); ++k) {
                int pos_idx =
                    gltfMesh[mesh_idx].primitives[k].attributes.POSITION;
                int norm_idx =
                    gltfMesh[mesh_idx].primitives[k].attributes.NORMAL;
                int tex_idx =
                    gltfMesh[mesh_idx].primitives[k].attributes.TEXCOORD_0;
                int indices_idx = gltfMesh[mesh_idx].primitives[k].indices;
                int material_idx = gltfMesh[mesh_idx].primitives[k].material;
                // position data fill
                int pos_buffer_view = gltfAccessor[pos_idx].bufferView;
                int pos_buffer = gltfBufferView[pos_buffer_view].buffer;
                size_t pos_byte_len =
                    gltfBufferView[pos_buffer_view].byteLength;
                size_t pos_offset = gltfBufferView[pos_buffer_view].byteOffset;
                float *pos_data = reinterpret_cast<float *>(
                    gltfBufferData[pos_buffer]->data() + pos_offset);
                int vert_idx = 0;
                for (int l = 0; l < gltfAccessor[pos_idx].count; ++l) {
                    if (gltfAccessor[pos_idx].type == VEC3) {
                        Vector3f position(pos_data[0], pos_data[1],
                                          pos_data[2]);
                        obj->get_mesh()->addVertex(vert_idx++, position);
                        pos_data += 3;
                    }
                }
                // face index fill
                int indices_buffer_view = gltfAccessor[indices_idx].bufferView;
                int indices_buffer = gltfBufferView[indices_buffer_view].buffer;
                size_t indices_offset =
                    gltfBufferView[indices_buffer_view].byteOffset;
                unsigned short *indices_data =
                    reinterpret_cast<unsigned short *>(
                        gltfBufferData[indices_buffer]->data() +
                        indices_offset);
                int face_idx = 0;

                for (int l = 0; l < gltfAccessor[indices_idx].count; l += 3) {
                    if (gltfAccessor[indices_idx].type == SCALAR) {
                        vector<int> vert(3, 0);
                        vert[0] = indices_data[l];
                        vert[1] = indices_data[l + 1];
                        vert[2] = indices_data[l + 2];
                        obj->get_mesh()->addFace(face_idx++, vert);
                    }
                }
                // tex coord data fill
                int tex_buffer_view = gltfAccessor[tex_idx].bufferView;
                int tex_buffer = gltfBufferView[tex_buffer_view].buffer;
                size_t tex_byte_len =
                    gltfBufferView[tex_buffer_view].byteLength;
                size_t tex_offset = gltfBufferView[tex_buffer_view].byteOffset;
                float *tex_data = reinterpret_cast<float *>(
                    gltfBufferData[tex_buffer]->data() + tex_offset);
                vert_idx = 0;
                for (int l = 0; l < gltfAccessor[tex_idx].count; ++l) {
                    if (gltfAccessor[tex_idx].type == VEC2) {
                        Vector2f tex(tex_data[0], tex_data[1]);
                        obj->get_mesh()->setVertexTextureCoord(vert_idx++, tex);
                        tex_data += 2;
                    }
                }
                int norm_buffer_view = gltfAccessor[norm_idx].bufferView;
                int norm_buffer = gltfBufferView[norm_buffer_view].buffer;
                size_t norm_byte_len =
                    gltfBufferView[norm_buffer_view].byteLength;
                size_t norm_offset =
                    gltfBufferView[norm_buffer_view].byteOffset;
                float *norm_data = reinterpret_cast<float *>(
                    gltfBufferData[norm_buffer]->data() + norm_offset);
                vert_idx = 0;
                for (int l = 0; l < gltfAccessor[norm_idx].count; ++l) {
                    if (gltfAccessor[norm_idx].type == VEC3) {
                        Vector3f norm(norm_data[0], norm_data[1], norm_data[2]);
                        obj->get_mesh()->setVertexNormal(vert_idx++, norm);
                        norm_data += 3;
                    }
                }
                // material data fill
                int norm_tex_id =
                    gltfMaterial[material_idx].normalTexture.index;
                int base_color_id =
                    gltfMaterial[material_idx]
                        .pbrMetallicRoughness.baseColorTexture.index;
                if (norm_tex_id == -1) {
                    Vector3f default_normal(0.5, 0.5, 1.0);
                    obj->get_mesh()->material->normTextureId =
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
                        obj->get_mesh()->material->normTextureId =
                            texture.loadTexture(
                                image_data, image_bytes, IMAGE_JPEG,
                                gltfSampler[normSampler].texParams);
                    } else if (gltfImage[source].uri.size()) {
                        obj->get_mesh()->material->normTextureId =
                            texture.loadTexture(
                                gltfImage[source].uri,
                                gltfSampler[normSampler].texParams);
                    }
                }
                if (base_color_id == -1) {
                    Vector3f kd(0.7216, 0.451, 0.2);
                    obj->get_mesh()->material->diffuseTextureId =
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
                        obj->get_mesh()->material->diffuseTextureId =
                            texture.loadTexture(
                                image_data, image_bytes, IMAGE_JPEG,
                                gltfSampler[diffuseSampler].texParams);
                    } else if (gltfImage[source].uri.size()) {
                        obj->get_mesh()->material->diffuseTextureId =
                            texture.loadTexture(
                                gltfImage[source].uri,
                                gltfSampler[diffuseSampler].texParams);
                    }
                }
            }
            Matrix3d rot = node.rotation.toRotationMatrix();
            // cout<<"rot="<<rot<<endl;
            glm::mat4 scale(1.0);
            glm::mat4 translation(1.0);
            glm::mat4 rotation(1.0);
            scale = glm::scale(scale, glm::vec3(node.scale.x(), node.scale.y(),
                                                node.scale.z()));
            translation =
                glm::translate(translation, glm::vec3(node.translation.x(),
                                                      node.translation.y(),
                                                      node.translation.z()));
            // cout<<"trans="<<node.translation<<endl;
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) {
                    rotation[i][j] = rot(j, i);
                }
            }
            obj->get_mesh()->translation = translation;
            obj->get_mesh()->scale = scale;
            obj->get_mesh()->rotation = rotation;
            obj->get_mesh()->meshFinalized();
            sc->AddObject(obj);
        }
    } else {
        for (int i = 0; i < node_size; ++i) {
            int node_idx = node.children[i];
            recursiveGLTFNodeHandle(sc, gltfNode[node_idx]);
        }
    }
}

void GLTF::addToScene(Scene *sc) {
    for (size_t i = 0; i < gltfScene.size(); ++i) {
        for (size_t j = 0; j < gltfScene[i].nodes_index.size(); ++j) {
            int node_idx = gltfScene[i].nodes_index[j];
            // cout<<"node
            // id="<<node_idx<<"mesh="<<gltfNode[node_idx].mesh_index<<endl;
            recursiveGLTFNodeHandle(sc, gltfNode[node_idx]);
        }
    }
    gltfScene.clear();
    gltfNode.clear();
    gltfMaterial.clear();
    gltfMesh.clear();
    gltfAccessor.clear();
    gltfTexture.clear();
    gltfImage.clear();
    gltfSampler.clear();
    gltfBufferView.clear();
    for (auto &bd : gltfBufferData)
        bd.reset();
    gltfBufferData.clear();
    // sc->AddObject();
}
