#include "mesh_loader.h"
#include "logger/logger.h"
#include "polygon_mesh.h"
#include "render/material/material.h"

namespace vernon {
namespace render {

MtlLoader::MtlLoader(const std::string &dir, const std::string &name) : mtl_dir(dir), mtl_filename(name) {}

void MtlLoader::operator>>(std::unordered_map<std::string, std::shared_ptr<BlinnPhongMaterial>> &mtl) {
    std::string mtlFilePath = mtl_dir + mtl_filename;
    std::fstream mtl_stream(mtlFilePath);
    if (!mtl_stream.is_open()) {
        VLogging.getLogger("Render").VWarning("material file {} open failed", mtlFilePath);
        return;
    }
    std::string line;
    std::string name;
    while (getline(mtl_stream, line)) {
        std::string value;
        std::stringstream ss(line);
        if (ss >> value) {
            if (value == "newmtl") {
                ss >> value;
                mtl[value] = std::make_shared<BlinnPhongMaterial>();
                mtl[value]->name() = value;
                name = value;
            }
            if (value == "Ns") {
                ss >> value;
                mtl[name]->setShininess(stof(value));
            }
            if (value == "Ni") {
                ss >> value;
                mtl[name]->setNi(stof(value));
            }
            if (value == "Ka") {
                int i = 0;
                Eigen::Vector3f ka;
                while (ss >> value) {
                    ka(i++) = stof(value);
                }
                mtl[name]->setAmbientColor(ka);
            }
            if (value == "Kd") {
                int i = 0;
                Eigen::Vector3f kd;
                while (ss >> value) {
                    kd(i++) = stof(value);
                }
                mtl[name]->setDiffuseColor(kd);
            }
            if (value == "Ks") {
                int i = 0;
                Eigen::Vector3f ks;
                while (ss >> value) {
                    ks(i++) = stof(value);
                }
                mtl[name]->setSpecularColor(ks);
            }
            if (value == "Ke") {
                int i = 0;
                Eigen::Vector3f ke;
                while (ss >> value) {
                    ke(i++) = stof(value);
                }
                mtl[name]->setEmissiveColor(ke);
            }
            if (value == "d") {
                ss >> value;
                mtl[name]->setTransparency(stof(value));
            }
            if (value == "illum") {
                ss >> value;
                mtl[name]->setIllumModel(stoi(value));
            }
            if (value == "map_Kd") {
                ss >> value;
                std::string diffuse_texture = mtl_dir + value;
                mtl[name]->setDiffuseMap(diffuse_texture);
            }
        }
    }
    mtl_stream.close();
}

void MtlLoader::operator<<(std::unordered_map<std::string, std::shared_ptr<BlinnPhongMaterial>> &mtl) {}

} // namespace render

namespace geometry {

ObjLoader::ObjLoader(const std::string &filename_) : filename(filename_) {}

void ObjLoader::operator>>(PolygonMesh &obj) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        VLogging.getLogger("Geometry").VWarning("object file {} open failed", filename);
        return;
    }

    std::string line;
    std::vector<Eigen::Vector3f> normals;
    std::vector<Eigen::Vector2f> textures;
    std::string cur_mesh_group_name = "VernonDefaultMeshGroup";

    MaterialGroup current_mesh_group;
    int vertex_id = 0;
    int face_id = 0;
    std::unordered_map<std::string, std::shared_ptr<render::BlinnPhongMaterial>> materials;
    while (getline(file, line)) {
        std::string value;
        std::stringstream ss(line);
        if (ss >> value) {
            if (value == "v") {
                Eigen::Vector3f point;
                int i = 0;
                while (ss >> value) {
                    point(i++) = stof(value);
                }
                obj.addVertex(vertex_id++, point, cur_mesh_group_name);
            } else if (value == "vn") {
                Eigen::Vector3f point;
                int i = 0;
                while (ss >> value) {
                    point(i++) = stof(value);
                }
                normals.emplace_back(point);

            } else if (value == "vt") {
                Eigen::Vector3f point;
                int i = 0;
                while (ss >> value) {
                    point(i++) = stof(value);
                }
                Eigen::Vector2f tex(i);
                for (int k = 0; k < i; ++k) {
                    tex(k) = point(k);
                }
                textures.emplace_back(tex);

            } else if (value == "f") {
                std::vector<int> idx;
                while (ss >> value) {
                    std::string strs = value + "/";
                    size_t pos = strs.find("/");
                    std::vector<std::string> res;
                    while (pos != std::string::npos) {
                        std::string temp = strs.substr(0, pos);
                        res.emplace_back(temp);
                        // split str
                        strs = strs.substr(pos + 1, strs.size());
                        pos = strs.find("/");
                    }
                    std::string v_idx;
                    std::string vt_idx;
                    std::string vn_idx;
                    if (res.size() == 1)
                        v_idx = res[0];
                    else if (res.size() == 2) {
                        v_idx = res[0];
                        vt_idx = res[1];
                        obj.setTexCoord(stoi(v_idx) - 1, textures[stoi(vt_idx) - 1]);
                    } else if (res.size() == 3) {
                        v_idx = res[0];
                        vt_idx = res[1];
                        vn_idx = res[2];
                        obj.setTexCoord(stoi(v_idx) - 1, textures[stoi(vt_idx) - 1]);
                        obj.setNormal(stoi(v_idx) - 1, normals[stoi(vn_idx) - 1]);
                    }
                    idx.emplace_back(stoi(v_idx) - 1);
                }
                obj.addFace(face_id++, idx, cur_mesh_group_name);
            } else if (value == "#") {
                continue;
            } else if (value == "usemtl") {
                ss >> value;
                if (materials.find(value) != materials.end()) {
                    // std::cout << "mtl name=" << value << std::endl;
                    obj.applyMaterial(materials[value], cur_mesh_group_name);
                }
            } else if (value == "s") {
                ss >> value;
                if (value != "off") {
                    obj.setSmoothLevel(stoi(value), cur_mesh_group_name);
                } else
                    obj.setSmoothLevel(0, cur_mesh_group_name);
            } else if (value == "mtllib") {
                ss >> value;
                std::string mtl_dir;
                std::string::size_type pos = filename.find_last_of('/');
                if (pos != std::string::npos) {
                    mtl_dir += filename.substr(0, pos + 1);
                }
                render::MtlLoader mtl_loader(mtl_dir, value);
                mtl_loader >> materials;
            } else if (value == "o") {
                ss >> value;
                cur_mesh_group_name = value;
                // obj.setMaterialGroup(value, current_mesh_group);
            } else {
                VLogging.getLogger("Geometry").VWarning("keyword {} do not support yet", value);
                continue;
            }
        }
    }
    file.close();
    obj.meshFinalized();
}

void ObjLoader::operator<<(PolygonMesh &obj) {
    std::ofstream obj_file(filename);
    if (!obj_file.is_open()) {
        std::cout << "save file failed" << std::endl;
        return;
    }
    int serial_id = 1;
    std::unordered_map<int, int> vid_to_serial;
    for (auto it = obj.getVertices().begin(); it != obj.getVertices().end(); ++it) {
        std::string vertex_info = "v";
        vertex_info += " " + std::to_string(it->second->position.x());
        vertex_info += " " + std::to_string(it->second->position.y());
        vertex_info += " " + std::to_string(it->second->position.z()) + "\n";
        obj_file << vertex_info;
        vid_to_serial[it->first] = serial_id++;
    }
    for (auto it = obj.getFaces().begin(); it != obj.getFaces().end(); ++it) {
        std::vector<int> &v_ids = obj.getFaceVertices(it->first);
        std::string face_info = "f";
        for (auto &v : v_ids) {
            face_info += " " + std::to_string(vid_to_serial[v]);
        }
        face_info += "\n";
        obj_file << face_info;
    }
    obj_file.close();
}

} // namespace geometry
} // namespace vernon
