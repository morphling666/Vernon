#include "assimp_adaptor.h"
#include "scene/material_import.h"
#include "utils/format.hpp"
#include "utils/option.hpp"

#include <assimp/scene.h>

using namespace vernon::geometry;

namespace vernon {

namespace {

using render::material::LitMaterialDesc;
using render::material::MaterialTexture;

/// A metallic-roughness material when the file gives any of its terms, else its Phong terms.
MaterialRef importMaterial(const std::filesystem::path &base_path, const aiMaterial *ai_mat) {
    const auto map = [&](aiTextureType type, render::TextureContent content) -> Option<MaterialTexture> {
        aiString tex_path;
        if (ai_mat->GetTexture(type, 0, &tex_path) != AI_SUCCESS) {
            return std::nullopt;
        }
        return importTextureFile(base_path.parent_path().append(tex_path.C_Str()), content);
    };
    aiColor4D color;
    LitMaterialDesc desc;
    const bool has_base_color = ai_mat->Get(AI_MATKEY_BASE_COLOR, color) == AI_SUCCESS;
    if (has_base_color) {
        desc.base_color = Eigen::Vector4f(color.r, color.g, color.b, color.a);
    }
    desc.metallic = 0.9F;
    desc.roughness = 0.2F;
    const bool has_metallic = ai_mat->Get(AI_MATKEY_METALLIC_FACTOR, desc.metallic) == AI_SUCCESS;
    const bool has_roughness = ai_mat->Get(AI_MATKEY_ROUGHNESS_FACTOR, desc.roughness) == AI_SUCCESS;
    desc.base_color_map = map(aiTextureType_BASE_COLOR, render::TextureContent::Color);
    if (!has_base_color && !has_metallic && !has_roughness && !desc.base_color_map) {
        Eigen::Vector4f diffuse = Eigen::Vector4f::Ones();
        if (ai_mat->Get(AI_MATKEY_COLOR_DIFFUSE, color) == AI_SUCCESS) {
            diffuse.head<3>() = Eigen::Vector3f(color.r, color.g, color.b);
        }
        ai_mat->Get(AI_MATKEY_OPACITY, diffuse.w());
        f32 shininess = 32.0F;
        ai_mat->Get(AI_MATKEY_SHININESS, shininess);
        desc = render::material::phongLitMaterial(diffuse, shininess);
        if (ai_mat->Get(AI_MATKEY_COLOR_EMISSIVE, color) == AI_SUCCESS) {
            desc.emissive = Eigen::Vector3f(color.r, color.g, color.b);
        }
        desc.base_color_map = map(aiTextureType_DIFFUSE, render::TextureContent::Color);
    }
    desc.normal_map = map(aiTextureType_NORMALS, render::TextureContent::Normal);
    return importedMaterial(render::material::makeLitMaterial(desc), ai_mat->GetName().C_Str());
}

template <typename MeshTy>
void assignMaterial(const std::filesystem::path &path, const aiMesh *ai_mesh, SurfaceMeshComponent<MeshTy> *mesh_comp,
                    const aiScene *ai_scene) {
    mesh_comp->setMaterial(importMaterial(path, ai_scene->mMaterials[ai_mesh->mMaterialIndex]));
}

void buildSurfaceMesh(const aiMesh *ai_mesh, geometry::NonDeformableMesh *smesh) {
    geometry::SurfaceMeshDescriptor *desc = smesh->getDescriptor();
    std::unordered_map<VertexId, Eigen::Vector3f> vn_data;
    for (unsigned int v = 0; v < ai_mesh->mNumVertices; v++) {
        const aiVector3D &vtx = ai_mesh->mVertices[v];
        desc->addVertex(v, Eigen::Vector3f(vtx.x, vtx.y, vtx.z));
        if (ai_mesh->HasNormals()) {
            const aiVector3D &n = ai_mesh->mNormals[v];
            vn_data[v] = Eigen::Vector3f(n.x, n.y, n.z);
        }
    }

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
    smesh->build();
}

void buildMeshOnObject(Object *obj, const aiMesh *ai_mesh, const aiScene *ai_scene,
                       const std::filesystem::path &base_path, AssimpSceneAdaptor::MeshKind kind) {
    if (kind == AssimpSceneAdaptor::NonDeformableKind) {
        auto *mesh_comp = obj->addGeometryComponent<NonDeformableMeshComponent>(ai_mesh->mName.C_Str());
        auto smesh = std::make_shared<geometry::NonDeformableMesh>();
        mesh_comp->setMesh(smesh);
        buildSurfaceMesh(ai_mesh, smesh.get());
        assignMaterial(base_path, ai_mesh, mesh_comp, ai_scene);
    } else if (kind == AssimpSceneAdaptor::DeformableKind) {
        auto *mesh_comp = obj->addGeometryComponent<DeformableMeshComponent>(ai_mesh->mName.C_Str());
        auto smesh = std::make_shared<geometry::DeformableMesh>();
        mesh_comp->setMesh(smesh);
        buildSurfaceMesh(ai_mesh, smesh.get());
        assignMaterial(base_path, ai_mesh, mesh_comp, ai_scene);
    } else if (kind == AssimpSceneAdaptor::EditableKind) {
        auto *mesh_comp = obj->addGeometryComponent<EditableMeshComponent>(ai_mesh->mName.C_Str());
        auto smesh = std::make_shared<geometry::EditableMesh>();
        mesh_comp->setMesh(smesh);
        buildSurfaceMesh(ai_mesh, smesh.get());
        assignMaterial(base_path, ai_mesh, mesh_comp, ai_scene);
    }
}

void applyNodeTransform(Object *obj, const aiNode *node, Object *parent) {
    const aiMatrix4x4 ai_transform = node->mTransformation;
    Eigen::Matrix4f transform;
    transform << ai_transform.a1, ai_transform.a2, ai_transform.a3, ai_transform.a4, ai_transform.b1, ai_transform.b2,
        ai_transform.b3, ai_transform.b4, ai_transform.c1, ai_transform.c2, ai_transform.c3, ai_transform.c4,
        ai_transform.d1, ai_transform.d2, ai_transform.d3, ai_transform.d4;

    auto [t, r, s] = utils::decomposeTransform<float, 3>(transform);
    /// set relative frame and scale
    obj->setRelativeFrame(t, r);
    obj->setLocalScale(s);
    if (parent != nullptr) {
        obj->setTransformParent(parent);
    }
}

} // anonymous namespace

AssimpSceneAdaptor::AssimpSceneAdaptor(const aiScene *ai_scene, const std::filesystem::path &base_path, MeshKind kind)
    : ai_scene_(ai_scene), base_path_(base_path), kind_(kind) {}

void AssimpSceneAdaptor::addToScene(Scene *scene) {
    aiNode *root_node = ai_scene_->mRootNode;
    // Skip the Assimp root node (often just a container)
    /// FIXME: root node may have transform that is not identity
    for (unsigned int i = 0; i < root_node->mNumChildren; i++) {
        processNode(scene, root_node->mChildren[i]);
    }
}

void AssimpSceneAdaptor::processNode(Scene *scene, const aiNode *node, Object *parent) {
    auto obj = std::make_shared<Object>(node->mName.C_Str());

    for (unsigned int i = 0; i < node->mNumMeshes; i++) {
        unsigned int mesh_idx = node->mMeshes[i];
        const aiMesh *ai_mesh = ai_scene_->mMeshes[mesh_idx];
        buildMeshOnObject(obj.get(), ai_mesh, ai_scene_, base_path_, kind_);
    }

    applyNodeTransform(obj.get(), node, parent);
    scene->addObject(obj);

    for (unsigned int i = 0; i < node->mNumChildren; i++) {
        processNode(scene, node->mChildren[i], obj.get());
    }
}

void AssimpSceneAdaptor::buildObjects(std::vector<std::shared_ptr<Object>> &objects) {
    aiNode *root_node = ai_scene_->mRootNode;
    for (unsigned int i = 0; i < root_node->mNumChildren; i++) {
        processNodeFlat(objects, root_node->mChildren[i]);
    }
}

void AssimpSceneAdaptor::processNodeFlat(std::vector<std::shared_ptr<Object>> &objects, const aiNode *node,
                                         Object *parent) {
    if (objects.size() == static_cast<size_t>(obj_num_)) {
        objects.emplace_back(std::make_shared<Object>(node->mName.C_Str()));
    }
    auto obj = objects[obj_num_++];

    for (unsigned int i = 0; i < node->mNumMeshes; i++) {
        unsigned int mesh_idx = node->mMeshes[i];
        const aiMesh *ai_mesh = ai_scene_->mMeshes[mesh_idx];
        buildMeshOnObject(obj.get(), ai_mesh, ai_scene_, base_path_, kind_);
    }

    applyNodeTransform(obj.get(), node, parent);

    for (unsigned int i = 0; i < node->mNumChildren; i++) {
        processNodeFlat(objects, node->mChildren[i], obj.get());
    }
}

} // namespace vernon
