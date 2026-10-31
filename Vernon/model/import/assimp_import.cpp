#include "model/import/assimp_import.h"
#include "model/import/imported_mesh.h"
#include "model/mesh_build.h"
#include "utils/format.hpp"
#include "utils/option.hpp"

#include <assimp/scene.h>

using namespace vernon::geometry;

namespace vernon {

namespace {

using render::material::LitMaterialDesc;

/// A metallic-roughness material when the file gives any of its terms, else its Phong terms.
ImportedMaterial importMaterial(const std::filesystem::path &base_path, const aiMaterial *ai_mat) {
    const auto map = [&](aiTextureType type, render::TextureContent content) -> Option<ImportedTexture> {
        aiString tex_path;
        if (ai_mat->GetTexture(type, 0, &tex_path) != AI_SUCCESS) {
            return none;
        }
        return ImportedTexture::file(base_path.parent_path().append(tex_path.C_Str()), content);
    };
    aiColor4D color;
    ImportedMaterial imported;
    imported.name = ai_mat->GetName().C_Str();
    LitMaterialDesc &desc = imported.desc;
    const bool has_base_color = ai_mat->Get(AI_MATKEY_BASE_COLOR, color) == AI_SUCCESS;
    if (has_base_color) {
        desc.base_color = Eigen::Vector4f(color.r, color.g, color.b, color.a);
    }
    desc.metallic = 0.9F;
    desc.roughness = 0.2F;
    const bool has_metallic = ai_mat->Get(AI_MATKEY_METALLIC_FACTOR, desc.metallic) == AI_SUCCESS;
    const bool has_roughness = ai_mat->Get(AI_MATKEY_ROUGHNESS_FACTOR, desc.roughness) == AI_SUCCESS;
    imported.maps.base_color = map(aiTextureType_BASE_COLOR, render::TextureContent::Color);
    if (!has_base_color && !has_metallic && !has_roughness && !imported.maps.base_color) {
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
        imported.maps.base_color = map(aiTextureType_DIFFUSE, render::TextureContent::Color);
    }
    imported.maps.normal = map(aiTextureType_NORMALS, render::TextureContent::Normal);
    return imported;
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
            if (ai_mesh->HasVertexColors(0)) {
                const aiColor4D &color = ai_mesh->mColors[0][vertex];
                corner.color = Eigen::Vector4f(color.r, color.g, color.b, color.a);
            }
            face.push_back(corner);
        }
        mesh.addFace(std::move(face), 0);
    }
    mesh.slot_names.emplace_back(ai_mat->GetName().C_Str());
    return mesh;
}

Result<ImportedRenderer, std::string> importRenderer(ImportedScene &scene, const aiScene &ai_scene,
                                                     const aiMesh *ai_mesh, const std::filesystem::path &base_path) {
    const aiMaterial *ai_mat = ai_scene.mMaterials[ai_mesh->mMaterialIndex];
    const std::string source = base_path.string() + " mesh '" + ai_mesh->mName.C_Str() + "'";
    auto description = describeImportedMesh(importedMesh(ai_mesh, ai_mat), source);
    if (!description) {
        return Err(std::move(description).unwrap_err());
    }
    auto geometry = buildGeometry(std::move(description).unwrap());
    if (!geometry) {
        return Err(source + ": " + std::move(geometry).unwrap_err());
    }
    ImportedRenderer renderer;
    renderer.name = ai_mesh->mName.C_Str();
    renderer.mesh = scene.meshes.size();
    scene.meshes.push_back({renderer.name, std::move(geometry).unwrap()});
    renderer.materials[0] = scene.materials.size();
    scene.materials.push_back(importMaterial(base_path, ai_mat));
    return Ok(std::move(renderer));
}

Result<SpaceTransform, std::string> nodeTransform(const aiNode *node) {
    const aiMatrix4x4 &ai_transform = node->mTransformation;
    Eigen::Matrix3d linear;
    linear << ai_transform.a1, ai_transform.a2, ai_transform.a3, ai_transform.b1, ai_transform.b2, ai_transform.b3,
        ai_transform.c1, ai_transform.c2, ai_transform.c3;
    const Eigen::Vector3d translation(ai_transform.a4, ai_transform.b4, ai_transform.c4);
    auto transform = utils::AffineTransform<f64, 3>::from(linear, translation);
    if (!transform) {
        return Err(std::string("Assimp node '") + node->mName.C_Str() + "' has no invertible transform");
    }
    return Ok(SpaceTransform(std::move(transform).unwrap()));
}

Result<Unit, std::string> importNode(ImportedScene &scene, const aiScene &ai_scene, const aiNode *node,
                                     Option<usize> parent, const std::filesystem::path &base_path) {
    auto transform = nodeTransform(node);
    if (!transform) {
        return Err(std::move(transform).unwrap_err());
    }
    const usize index = scene.nodes.size();
    ImportedNode imported;
    imported.name = node->mName.C_Str();
    imported.parent = parent;
    imported.parent_from_local = std::move(transform).unwrap();
    for (unsigned int i = 0; i < node->mNumMeshes; i++) {
        auto renderer = importRenderer(scene, ai_scene, ai_scene.mMeshes[node->mMeshes[i]], base_path);
        if (!renderer) {
            return Err(std::move(renderer).unwrap_err());
        }
        imported.renderers.push_back(std::move(renderer).unwrap());
    }
    scene.nodes.push_back(std::move(imported));
    for (unsigned int i = 0; i < node->mNumChildren; i++) {
        auto child = importNode(scene, ai_scene, node->mChildren[i], index, base_path);
        if (!child) {
            return child;
        }
    }
    return Ok(unit);
}

} // anonymous namespace

Result<ImportedScene, std::string> importAssimpScene(const aiScene &ai_scene, const std::filesystem::path &base_path) {
    ImportedScene scene;
    const aiNode *root_node = ai_scene.mRootNode;
    // Formats without a hierarchy (PLY, STL) put their meshes on the root itself.
    if (root_node->mNumMeshes > 0 || !root_node->mTransformation.IsIdentity()) {
        auto imported = importNode(scene, ai_scene, root_node, none, base_path);
        if (!imported) {
            return Err(std::move(imported).unwrap_err());
        }
        return Ok(std::move(scene));
    }
    for (unsigned int i = 0; i < root_node->mNumChildren; i++) {
        auto imported = importNode(scene, ai_scene, root_node->mChildren[i], none, base_path);
        if (!imported) {
            return Err(std::move(imported).unwrap_err());
        }
    }
    return Ok(std::move(scene));
}

} // namespace vernon
