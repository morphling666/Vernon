#include "assimp_adaptor.h"
#include "scene/imported_mesh.h"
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

ImportedMesh importedMesh(const aiMesh *ai_mesh, const aiMaterial *ai_mat) {
    ImportedMesh mesh;
    for (unsigned int v = 0; v < ai_mesh->mNumVertices; v++) {
        const aiVector3D &vertex = ai_mesh->mVertices[v];
        mesh.points.emplace_back(vertex.x, vertex.y, vertex.z);
    }
    for (unsigned int f = 0; f < ai_mesh->mNumFaces; f++) {
        const aiFace &ai_face = ai_mesh->mFaces[f];
        std::vector<ImportedMesh::Corner> face;
        for (unsigned int j = 0; j < ai_face.mNumIndices; j++) {
            const unsigned int vertex = ai_face.mIndices[j];
            ImportedMesh::Corner corner{vertex, none, none};
            if (ai_mesh->HasNormals()) {
                const aiVector3D &normal = ai_mesh->mNormals[vertex];
                corner.normal = Eigen::Vector3f(normal.x, normal.y, normal.z);
            }
            if (ai_mesh->HasTextureCoords(0)) {
                const aiVector3D &uv = ai_mesh->mTextureCoords[0][vertex];
                corner.uv = Eigen::Vector2f(uv.x, uv.y);
            }
            face.push_back(corner);
        }
        mesh.addFace(std::move(face), 0);
    }
    mesh.slot_names.emplace_back(ai_mat->GetName().C_Str());
    return mesh;
}

Result<Unit, std::string> buildMeshOnObject(Object *obj, const aiMesh *ai_mesh, const aiScene *ai_scene,
                                            const std::filesystem::path &base_path, MeshDocument document) {
    const aiMaterial *ai_mat = ai_scene->mMaterials[ai_mesh->mMaterialIndex];
    const std::string source = base_path.string() + " mesh '" + ai_mesh->mName.C_Str() + "'";
    auto description = describeImportedMesh(importedMesh(ai_mesh, ai_mat), source);
    if (!description) {
        return Err(std::move(description).unwrap_err());
    }
    auto *mesh_comp = obj->addGeometryComponent<MeshComponent>(ai_mesh->mName.C_Str());
    auto built = mesh_comp->build(std::move(description).unwrap(), document);
    if (!built) {
        return Err(source + ": " + std::move(built).unwrap_err());
    }
    mesh_comp->setMaterial(importMaterial(base_path, ai_mat));
    return Ok(unit);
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

AssimpSceneAdaptor::AssimpSceneAdaptor(const aiScene *ai_scene, const std::filesystem::path &base_path,
                                       MeshDocument document)
    : ai_scene_(ai_scene), base_path_(base_path), document_(document) {}

Result<Unit, std::string> AssimpSceneAdaptor::addToScene(Scene *scene) {
    aiNode *root_node = ai_scene_->mRootNode;
    // Skip the Assimp root node (often just a container)
    /// FIXME: root node may have transform that is not identity
    for (unsigned int i = 0; i < root_node->mNumChildren; i++) {
        auto processed = processNode(scene, root_node->mChildren[i]);
        if (!processed) {
            return processed;
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> AssimpSceneAdaptor::processNode(Scene *scene, const aiNode *node, Object *parent) {
    auto obj = std::make_shared<Object>(node->mName.C_Str());

    for (unsigned int i = 0; i < node->mNumMeshes; i++) {
        unsigned int mesh_idx = node->mMeshes[i];
        const aiMesh *ai_mesh = ai_scene_->mMeshes[mesh_idx];
        auto built = buildMeshOnObject(obj.get(), ai_mesh, ai_scene_, base_path_, document_);
        if (!built) {
            return built;
        }
    }

    applyNodeTransform(obj.get(), node, parent);
    scene->addObject(obj);

    for (unsigned int i = 0; i < node->mNumChildren; i++) {
        auto processed = processNode(scene, node->mChildren[i], obj.get());
        if (!processed) {
            return processed;
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> AssimpSceneAdaptor::buildObjects(std::vector<std::shared_ptr<Object>> &objects) {
    aiNode *root_node = ai_scene_->mRootNode;
    for (unsigned int i = 0; i < root_node->mNumChildren; i++) {
        auto processed = processNodeFlat(objects, root_node->mChildren[i]);
        if (!processed) {
            return processed;
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> AssimpSceneAdaptor::processNodeFlat(std::vector<std::shared_ptr<Object>> &objects,
                                                              const aiNode *node, Object *parent) {
    if (objects.size() == static_cast<size_t>(obj_num_)) {
        objects.emplace_back(std::make_shared<Object>(node->mName.C_Str()));
    }
    auto obj = objects[obj_num_++];

    for (unsigned int i = 0; i < node->mNumMeshes; i++) {
        unsigned int mesh_idx = node->mMeshes[i];
        const aiMesh *ai_mesh = ai_scene_->mMeshes[mesh_idx];
        auto built = buildMeshOnObject(obj.get(), ai_mesh, ai_scene_, base_path_, document_);
        if (!built) {
            return built;
        }
    }

    applyNodeTransform(obj.get(), node, parent);

    for (unsigned int i = 0; i < node->mNumChildren; i++) {
        auto processed = processNodeFlat(objects, node->mChildren[i], obj.get());
        if (!processed) {
            return processed;
        }
    }
    return Ok(unit);
}

} // namespace vernon
