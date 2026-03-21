#ifndef VERNON_OBJECT_LOADER_H
#define VERNON_OBJECT_LOADER_H

#include "object.h"
#include "render/material/material.h"
#include <filesystem>
#include <fstream>

namespace vernon {

namespace render {

/// \brief .mtl file loader, include blinnphong and pbr material
class MaterialLoader {
public:
    MaterialLoader(const std::filesystem::path &mtl_path);
    std::unordered_map<std::string, MaterialCOW> &materials() { return mtls_; }

private:
    void parser(const std::filesystem::path &mtl_path);
    std::unordered_map<std::string, MaterialCOW> mtls_;
};

} // namespace render

/// \brief .obj file loader, include point, line, curve, surface and surface mesh
class ObjectLoader {
public:
    ObjectLoader(std::filesystem::path file_path);
    /// \brief load obj file
    template <typename MeshTy> std::vector<SurfaceMeshComponent<MeshTy> *> loadMeshComponents(Object &object) {
        std::vector<SurfaceMeshComponent<MeshTy> *> meshes;
        std::ifstream file(path_);
        if (!file.is_open()) {
            return meshes;
        }

        std::string line;
        std::string cur_group_name;
        std::string cur_object_name;
        int smooth_level = 0;

        std::vector<Eigen::Vector4f> v_data;
        std::vector<Eigen::Vector3f> vn_data;
        std::vector<Eigen::VectorXf> vt_data;

        render::MaterialCOW cur_material;
        std::unordered_map<std::string, render::MaterialCOW> materials;

        std::shared_ptr<MeshTy> cur_mesh;
        SurfaceMeshComponent<MeshTy> *cur_mesh_comp = nullptr;
        while (getline(file, line)) {
            std::string value;
            std::stringstream ss(line);
            if (ss >> value) {
                if (value == "v") {
                    // vertex position, with (x, y, z, [w]) coordinates, w is optional and default is 1.0
                    Eigen::Vector4f position(0, 0, 0, 1.0);
                    int i = 0;
                    while (ss >> value) {
                        position(i++) = stod(value);
                    }
                    v_data.emplace_back(std::move(position));
                } else if (value == "vn") {
                    // vertex normal, with (x, y, z) coordinates, might not be unit vector
                    Eigen::Vector3f normal;
                    int i = 0;
                    while (ss >> value) {
                        normal(i++) = stod(value);
                    }
                    vn_data.emplace_back(std::move(normal));

                } else if (value == "vt") {
                    // vertex texture coordinates (u, [v], [w]), v is optional default is 0, w is optional, default is 0
                    Eigen::Vector3f tex_coord(0, 0, 0);
                    int i = 0;
                    while (ss >> value) {
                        tex_coord(i++) = stod(value);
                    }
                    // support 1D, 2D, 3D coord
                    vt_data.emplace_back(tex_coord.segment(0, i));
                } else if (value == "f") {
                    if (!cur_mesh_comp) {
                        cur_mesh_comp = object.addGeometryComponent<SurfaceMeshComponent<MeshTy>>(cur_object_name);
                        cur_mesh = std::make_shared<MeshTy>();
                        cur_mesh_comp->setMesh(cur_mesh);
                        meshes.emplace_back(cur_mesh_comp);
                        // set material
                        if (cur_material) {
                            cur_mesh_comp->setMaterial(cur_material, cur_group_name);
                        }
                        // set smooth level
                        cur_mesh_comp->setSmoothLevel(smooth_level, cur_group_name);
                    }
                    auto *desc = cur_mesh->getDescriptor();
                    std::vector<geometry::VertexId> vertex_indice;
                    std::unordered_map<geometry::VertexId, geometry::VertexAttr> vertex_attrs;
                    while (ss >> value) {
                        // extract v/vt/vn data
                        auto v_vt_vn_idx = split<std::string>(value, "/");
                        std::vector<int> item_idx(v_vt_vn_idx.size());
                        // position is always required
                        item_idx[0] = stoi(v_vt_vn_idx[0].toValue());
                        int v_idx = item_idx[0] - 1;
                        // add vertex when add face, vertex id will not be duplicated add
                        desc->addVertex(v_idx, v_data[v_idx].head<3>());

                        vertex_attrs[v_idx].setAttr<f32>(VertexAttrTag{VertexAttrTag::Position},
                                                         v_data[v_idx].head<3>());

                        for (int i = 1; i < v_vt_vn_idx.size(); ++i) {
                            item_idx[i] = stoi(v_vt_vn_idx[i].toValue());
                            if (i == 1) {
                                // uv attr
                                int vt_idx = item_idx[i] - 1;
                                int uv_dim = vt_data[vt_idx].size();
                                u32 uv_id = (VertexAttrTag::UV1 & 0x000000ff) + uv_dim - 1;
                                auto kind = static_cast<VertexAttrTag::Kind>(
                                    uv_dim << 24 | 1 << 16 | static_cast<int>(DataType::F32) << 8 | uv_id);
                                vertex_attrs[v_idx].setAttr<f32>(VertexAttrTag{kind}, vt_data[vt_idx]);
                            } else if (i == 2) {
                                // normal attr
                                int vn_idx = item_idx[i] - 1;
                                vertex_attrs[v_idx].setAttr<f32>(VertexAttrTag{VertexAttrTag::Normal}, vn_data[vn_idx]);
                            }
                        }
                        vertex_indice.emplace_back(v_idx);
                    }
                    geometry::FaceId fid = desc->addFace(vertex_indice, vertex_attrs, cur_group_name);
                } else if (value == "#") {
                    // comment
                    continue;
                } else if (value == "usemtl") {
                    ss >> value;
                    if (materials.find(value) != materials.end()) {
                        cur_material = materials[value];
                    }
                } else if (value == "s") {
                    ss >> value;
                    smooth_level = 0;
                    if (value != "off") {
                        smooth_level = stoi(value);
                    }

                } else if (value == "mtllib") {
                    ss >> value;
                    std::filesystem::path mtl_path = value;
                    if (path_.has_parent_path()) {
                        mtl_path = path_.parent_path().append(value);
                    }
                    render::MaterialLoader mtl_loader(mtl_path);
                    materials = mtl_loader.materials();
                } else if (value == "o") {
                    // object start
                    ss >> value;
                    // new object
                    cur_object_name = value;
                    // reset geometry
                    if (cur_mesh) {
                        cur_mesh->commitDescriptor();
                        cur_mesh->build();
                    }
                    cur_mesh = nullptr;
                    cur_mesh_comp = nullptr;
                    // reset smooth level
                    smooth_level = 0;
                    // reset material
                    cur_material = render::MaterialCOW();
                } else if (value == "g") {
                    // group start
                    ss >> value;
                    cur_group_name = value;
                } else {
                    continue;
                }
            }
        }
        if (!cur_material && cur_mesh_comp) {
            cur_mesh_comp->setMaterial(utils::makeCopyOnWrite<render::BlinnPhongMaterial>());
        }
        if (cur_mesh) {
            cur_mesh->commitDescriptor();
            cur_mesh->build();
        }
        file.close();
        return meshes;
    }

private:
    std::filesystem::path path_;
};

} // namespace vernon

#endif