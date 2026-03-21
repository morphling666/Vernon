#include "importer.h"
#include "gltf.h"
#include "object_loader.h"
#include "scene/object.h"
#include "utils/option.hpp"

#include <algorithm>
#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>

using namespace vernon::geometry;
namespace vernon {

Importer::Importer(std::filesystem::path path, MeshKind kind, MeshFileFormat format, Flag flags)
    : kind_(kind), format_(format), flags_(flags), path_(std::move(path)) {}

Result<bool, std::string> Importer::operator>>(std::vector<std::shared_ptr<Object>> &objects) {
    if (format_ == MeshFileFormat::AUTO) {
        if (path_.extension() == ".obj") {
            format_ = MeshFileFormat::OBJ;
        } else if (path_.extension() == ".gltf" || path_.extension() == ".glb") {
            format_ = MeshFileFormat::GLTF;
        }
        std::cout << "extension=" << path_.extension() << std::endl;
    }
    if (format_ == MeshFileFormat::OBJ) {
        ObjectLoader loader(path_);
        if (!objects.size()) {
            objects.emplace_back(std::make_shared<Object>());
        }
        if (kind_ == DeformableKind) {
            loader.loadMeshComponents<DeformableMesh>(*objects[0]);
        } else if (kind_ == NonDeformableKind) {
            loader.loadMeshComponents<NonDeformableMesh>(*objects[0]);
        } else if (kind_ == EditableKind) {
            loader.loadMeshComponents<EditableMesh>(*objects[0]);
        }
    } else if (format_ == MeshFileFormat::GLTF) {
        GLTF gltf;
        /// TODO: load gltf, current gltf still work on old polygon mesh
    } else {
        // others use assimp
        Assimp::Importer importer;

        // 通用后处理标志
        unsigned int internal_flags = aiProcess_GenNormals | aiProcess_JoinIdenticalVertices;
        if (flags_ & Triangulate) {
            internal_flags |= aiProcess_Triangulate;
        }
        if (flags_ & FlipUV) {
            internal_flags |= aiProcess_FlipUVs;
        }

        // 加载模型（自动适配格式）
        const aiScene *scene = importer.ReadFile(path_.string().c_str(), internal_flags);
        if (!scene || !scene->mRootNode) {
            return Err<std::string>(importer.GetErrorString());
        }
        // processNode(scene->mRootNode, scene);
        // skip root node in assimp
        /// FIXME: root node may have transform may not be identical
        aiNode *root_node = scene->mRootNode;
        for (unsigned int i = 0; i < root_node->mNumChildren; i++) {
            processNode(objects, root_node->mChildren[i], scene);
        }
    }

    return Ok(true);
}

Option<utils::CopyOnWrite<render::PBRMaterial>> getPBRMaterial(const std::filesystem::path &base_path,
                                                               const aiMaterial *ai_mat) {
    auto pbr = utils::makeCopyOnWrite<render::PBRMaterial>();
    pbr.sharedWrite()->name() = ai_mat->GetName().C_Str();
    aiColor4D base_color;
    // baseColor.r/g/b/a
    bool has_base_color = false;
    bool has_metallic_roughtness = false;
    if (ai_mat->Get(AI_MATKEY_BASE_COLOR, base_color) == AI_SUCCESS) {
        pbr.sharedWrite()->base_color_factor = Eigen::Vector4f(base_color.r, base_color.g, base_color.b, base_color.a);
        has_base_color = true;
    }
    float metallic = 0;
    if (ai_mat->Get(AI_MATKEY_METALLIC_FACTOR, metallic) == AI_SUCCESS) {
        pbr.sharedWrite()->metallic = metallic;
        has_metallic_roughtness = true;
    }
    float roughness = 0;
    if (ai_mat->Get(AI_MATKEY_ROUGHNESS_FACTOR, roughness) == AI_SUCCESS) {
        pbr.sharedWrite()->roughness = roughness;
        has_metallic_roughtness = true;
    }
    aiString tex_path;
    if (ai_mat->GetTexture(aiTextureType_BASE_COLOR, 0, &tex_path) == AI_SUCCESS) {
        std::filesystem::path base_color_texture = base_path.parent_path().append(tex_path.C_Str());
        pbr.sharedWrite()->setAlbedoMap(base_color_texture.string());
        has_base_color = true;
    }
    if (ai_mat->GetTexture(aiTextureType_NORMALS, 0, &tex_path) == AI_SUCCESS) {
        std::filesystem::path normal_texture = base_path.parent_path().append(tex_path.C_Str());
        pbr.sharedWrite()->setNormalMap(normal_texture.string());
    }
    if (has_base_color | has_metallic_roughtness) {
        return pbr;
    }
    return std::nullopt;
}

utils::CopyOnWrite<render::BlinnPhongMaterial> fallbackBlinnPhongMaterial(const std::filesystem::path &base_path,
                                                                          const aiMaterial *ai_mat) {
    // 纹理（PBR baseColor 或 Blinn-Phong diffuse）
    auto blinnphong = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
    blinnphong.sharedWrite()->name() = ai_mat->GetName().C_Str();
    aiColor4D color;
    if (ai_mat->Get(AI_MATKEY_COLOR_DIFFUSE, color) == AI_SUCCESS) {
        blinnphong.sharedWrite()->setDiffuseColor(Eigen::Vector3f(color.r, color.g, color.b));
    }
    if (ai_mat->Get(AI_MATKEY_COLOR_SPECULAR, color) == AI_SUCCESS) {
        blinnphong.sharedWrite()->setSpecularColor(Eigen::Vector3f(color.r, color.g, color.b));
    }
    if (ai_mat->Get(AI_MATKEY_COLOR_AMBIENT, color) == AI_SUCCESS) {
        blinnphong.sharedWrite()->setAmbientColor(Eigen::Vector3f(color.r, color.g, color.b));
    }
    if (ai_mat->Get(AI_MATKEY_COLOR_EMISSIVE, color) == AI_SUCCESS) {
        blinnphong.sharedWrite()->setEmissiveColor(Eigen::Vector3f(color.r, color.g, color.b));
    }
    if (ai_mat->Get(AI_MATKEY_COLOR_REFLECTIVE, color) == AI_SUCCESS) {
        /// TODO: add reflective color
    }
    if (ai_mat->Get(AI_MATKEY_COLOR_TRANSPARENT, color) == AI_SUCCESS) {
        /// TODO: add transparent color
    }
    float transprency = 0;
    if (ai_mat->Get(AI_MATKEY_TRANSPARENCYFACTOR, transprency) == AI_SUCCESS) {
        blinnphong.sharedWrite()->setTransparency(transprency);
    }
    float shininess = 0;
    if (ai_mat->Get(AI_MATKEY_SHININESS, shininess) == AI_SUCCESS) { // Ns
        blinnphong.sharedWrite()->setShininess(shininess);
    }
    float ior = 1.0f;
    if (ai_mat->Get(AI_MATKEY_REFRACTI, ior) == AI_SUCCESS) { // Ni
        blinnphong.sharedWrite()->setNi(ior);
    }
    aiString tex_path;
    if (ai_mat->GetTexture(aiTextureType_DIFFUSE, 0, &tex_path) == AI_SUCCESS) {
        std::filesystem::path diffuse_texture = base_path.parent_path().append(tex_path.C_Str());
        blinnphong.sharedWrite()->setDiffuseMap(diffuse_texture.string());
    }

    if (ai_mat->GetTexture(aiTextureType_SPECULAR, 0, &tex_path) == AI_SUCCESS) {
        std::filesystem::path specular_texture = base_path.parent_path().append(tex_path.C_Str());
        blinnphong.sharedWrite()->setSpecularMap(specular_texture.string());
    }

    return blinnphong;
}

template <typename MeshTy>
void assignMaterial(const std::filesystem::path &path, const aiMesh *ai_mesh, SurfaceMeshComponent<MeshTy> *mesh_comp,
                    const aiScene *ai_scene) {
    int mat_idx = ai_mesh->mMaterialIndex;
    const aiMaterial *ai_mat = ai_scene->mMaterials[mat_idx];
    auto pbr = getPBRMaterial(path, ai_mat);
    if (!pbr.has_value()) {
        auto blinnphong = fallbackBlinnPhongMaterial(path, ai_mat);
        mesh_comp->setMaterial(blinnphong);
    } else {
        mesh_comp->setMaterial(pbr.value());
    }
}

void buildSurfaceMesh(const aiMesh *ai_mesh, geometry::NonDeformableMesh *smesh) {
    geometry::SurfaceMeshDescriptor *desc = smesh->getDescriptor();
    // normal data
    std::unordered_map<VertexId, Eigen::Vector3f> vn_data;
    // tangent data
    // std::unordered_map<VertexId, Eigen::Vector3f> vt_data;
    // // bitanent data
    // std::unordered_map<VertexId, Eigen::Vector3f> vbt_data;
    for (unsigned int v = 0; v < ai_mesh->mNumVertices; v++) {
        const aiVector3D &vtx = ai_mesh->mVertices[v];
        desc->addVertex(v, Eigen::Vector3f(vtx.x, vtx.y, vtx.z));
        if (ai_mesh->HasNormals()) {
            const aiVector3D &n = ai_mesh->mNormals[v];
            vn_data[v] = Eigen::Vector3f(n.x, n.y, n.z);
        }
        // if (ai_mesh->HasTangentsAndBitangents()) {
        //     const aiVector3D &t = ai_mesh->mTangents[v];
        //     const aiVector3D &bt = ai_mesh->mBitangents[v];
        //     vt_data[v] = Eigen::Vector3f(t.x, t.y, t.z);
        //     vbt_data[v] = Eigen::Vector3f(bt.x, bt.y, bt.z);
        // }
    }

    // 添加所有面
    for (unsigned int f = 0; f < ai_mesh->mNumFaces; f++) {
        const aiFace &face = ai_mesh->mFaces[f];
        std::vector<int> face_indices;
        face_indices.reserve(3);
        std::unordered_map<VertexId, VertexAttr> attrs;
        for (unsigned int j = 0; j < face.mNumIndices; j++) {
            int vid = face.mIndices[j];
            for (u32 i = 0; i < AI_MAX_NUMBER_OF_TEXTURECOORDS; ++i) {
                if (ai_mesh->HasTextureCoords(i)) {
                    const aiVector3D &tex_coord = ai_mesh->mTextureCoords[i][vid];
                    u32 dim = ai_mesh->mNumUVComponents[i];
                    Eigen::VectorXf uv(dim);
                    for (u32 d = 0; d < dim; ++d) {
                        uv(d) = tex_coord[d];
                    }
                    u32 uv_id = (VertexAttrTag::UV1 & 0x000000ff) + dim - 1;
                    auto kind = static_cast<VertexAttrTag::Kind>(dim << 24 | 1 << 16 |
                                                                 static_cast<int>(DataType::F32) << 8 | uv_id);
                    attrs[vid].setAttr<f32>(VertexAttrTag{kind, i}, uv);
                }
                attrs[vid].setAttr<f32>(VertexAttrTag{VertexAttrTag::Position}, smesh->vertex(vid));
                attrs[vid].setAttr<f32>(VertexAttrTag{VertexAttrTag::Normal}, vn_data[vid]);
                /// TODO: add color/tangent/bitangent attr
            }

            face_indices.push_back(vid);
        }

        desc->addFace(f, face_indices, attrs);
    }
    smesh->commitDescriptor();
    // build mesh which remove useless data
    smesh->build();
}

void Importer::processNode(std::vector<std::shared_ptr<Object>> &objects, const aiNode *node, const aiScene *scene,
                           Object *parent_obj) {
    // 处理当前节点的所有 mesh
    if (objects.size() == obj_num_) {
        objects.emplace_back(std::make_shared<Object>(node->mName.C_Str()));
    }
    auto obj = objects[obj_num_++];
    utils::println("process object name={}", obj->name());
    for (unsigned int i = 0; i < node->mNumMeshes; i++) {
        unsigned int meshIdx = node->mMeshes[i];
        const aiMesh *ai_mesh = scene->mMeshes[meshIdx];
        utils::println("process mesh name={}", ai_mesh->mName.C_Str());
        // 创建 SurfaceMesh，添加顶点和面
        if (kind_ == NonDeformableKind) {
            auto *mesh_comp = obj->addGeometryComponent<NonDeformableMeshComponent>(ai_mesh->mName.C_Str());
            auto smesh = std::make_shared<geometry::NonDeformableMesh>();
            mesh_comp->setMesh(smesh);
            buildSurfaceMesh(ai_mesh, smesh.get());
            assignMaterial(path_, ai_mesh, mesh_comp, scene);
        } else if (kind_ == DeformableKind) {
            auto *mesh_comp = obj->addGeometryComponent<DeformableMeshComponent>(ai_mesh->mName.C_Str());
            auto smesh = std::make_shared<geometry::DeformableMesh>();
            mesh_comp->setMesh(smesh);
            buildSurfaceMesh(ai_mesh, smesh.get());
            assignMaterial(path_, ai_mesh, mesh_comp, scene);
        } else if (kind_ == EditableKind) {
            auto *mesh_comp = obj->addGeometryComponent<EditableMeshComponent>(ai_mesh->mName.C_Str());
            auto smesh = std::make_shared<geometry::EditableMesh>();
            mesh_comp->setMesh(smesh);
            buildSurfaceMesh(ai_mesh, smesh.get());
            assignMaterial(path_, ai_mesh, mesh_comp, scene);
        }
    }
    // set transform
    const aiMatrix4x4 ai_transform = node->mTransformation;
    Eigen::Matrix4f transform;
    transform << ai_transform.a1, ai_transform.a2, ai_transform.a3, ai_transform.a4, ai_transform.b1, ai_transform.b2,
        ai_transform.b3, ai_transform.b4, ai_transform.c1, ai_transform.c2, ai_transform.c3, ai_transform.c4,
        ai_transform.d1, ai_transform.d2, ai_transform.d3, ai_transform.d4;

    auto [t, r, s] = utils::decomposeTransform<float, 3>(transform);
    /// FIXME: assume frame have no scale
    obj->setRelativeFrame(t, r);
    obj->setLocalScale(s);
    if (parent_obj != nullptr) {
        obj->setTransformParent(parent_obj);
    }
    // 递归处理子节点
    for (unsigned int i = 0; i < node->mNumChildren; i++) {
        processNode(objects, node->mChildren[i], scene, obj.get());
    }
}

} // namespace vernon