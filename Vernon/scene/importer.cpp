#include "importer.h"
#include "assimp_adaptor.h"
#include "gltf_adaptor.h"
#include "object_loader.h"
#include "scene/object.h"

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <iostream>

using namespace vernon::geometry;
namespace vernon {

Importer::Importer(std::filesystem::path path, MeshKind kind, MeshFileFormat format, Flag flags)
    : kind_(kind), format_(format), flags_(flags), path_(std::move(path)) {}

void Importer::resolveFormat() {
    if (format_ != MeshFileFormat::AUTO) {
        return;
    }
    auto ext = path_.extension();
    if (ext == ".obj") {
        format_ = MeshFileFormat::OBJ;
    } else if (ext == ".gltf" || ext == ".glb") {
        format_ = MeshFileFormat::GLTF;
    }
    // Leave as AUTO for Assimp fallback
}

void Importer::addToScene(Scene *scene, SkinAnimationSystem *anim_sys) {
    resolveFormat();

    if (format_ == MeshFileFormat::GLTF) {
        GLTFParser parser(path_);
        GLTFSceneAdaptor adaptor(parser.data());
        adaptor.addToScene(scene, anim_sys);
    } else if (format_ == MeshFileFormat::OBJ) {
        // OBJ: use ObjectLoader then add objects to scene
        ObjectLoader loader(path_);
        auto obj = std::make_shared<Object>();
        if (kind_ == DeformableKind) {
            loader.loadMeshComponents<DeformableMesh>(*obj);
        } else if (kind_ == NonDeformableKind) {
            loader.loadMeshComponents<NonDeformableMesh>(*obj);
        } else if (kind_ == EditableKind) {
            loader.loadMeshComponents<EditableMesh>(*obj);
        }
        scene->addObject(obj);
    } else {
        Assimp::Importer importer;
        unsigned int internal_flags = aiProcess_GenNormals | aiProcess_JoinIdenticalVertices;
        if (flags_ & Triangulate) {
            internal_flags |= aiProcess_Triangulate;
        }
        if (flags_ & FlipUV) {
            internal_flags |= aiProcess_FlipUVs;
        }

        const aiScene *ai_scene = importer.ReadFile(path_.string().c_str(), internal_flags);
        if (ai_scene == nullptr || ai_scene->mRootNode == nullptr) {
            std::cerr << "Importer::addToScene error: " << importer.GetErrorString() << std::endl;
            return;
        }

        auto assimp_kind = static_cast<AssimpSceneAdaptor::MeshKind>(kind_);
        AssimpSceneAdaptor adaptor(ai_scene, path_, assimp_kind);
        adaptor.addToScene(scene);
    }
}

Result<bool, std::string> Importer::operator>>(std::vector<std::shared_ptr<Object>> &objects) {
    resolveFormat();

    if (format_ == MeshFileFormat::OBJ) {
        ObjectLoader loader(path_);
        if (objects.empty()) {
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
        /// TODO: GLTF via operator>> is not supported; use addToScene instead
    } else {
        Assimp::Importer importer;
        unsigned int internal_flags = aiProcess_GenNormals | aiProcess_JoinIdenticalVertices;
        if (flags_ & Triangulate) {
            internal_flags |= aiProcess_Triangulate;
        }
        if (flags_ & FlipUV) {
            internal_flags |= aiProcess_FlipUVs;
        }

        const aiScene *ai_scene = importer.ReadFile(path_.string().c_str(), internal_flags);
        if (ai_scene == nullptr || ai_scene->mRootNode == nullptr) {
            return Err<std::string>(importer.GetErrorString());
        }

        auto assimp_kind = static_cast<AssimpSceneAdaptor::MeshKind>(kind_);
        AssimpSceneAdaptor adaptor(ai_scene, path_, assimp_kind);
        adaptor.buildObjects(objects);
    }

    return Ok(true);
}

} // namespace vernon
