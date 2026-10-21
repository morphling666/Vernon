#include "importer.h"
#include "assimp_adaptor.h"
#include "gltf_adaptor.h"
#include "object_loader.h"
#include "scene/object.h"

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>

namespace vernon {

namespace {

unsigned int assimpFlags(Importer::Flag flags) {
    unsigned int internal_flags = aiProcess_GenNormals | aiProcess_JoinIdenticalVertices;
    if (flags & Importer::Triangulate) {
        internal_flags |= aiProcess_Triangulate;
    }
    if (flags & Importer::FlipUV) {
        internal_flags |= aiProcess_FlipUVs;
    }
    return internal_flags;
}

} // namespace

Importer::Importer(std::filesystem::path path, MeshDocument document, MeshFileFormat format, Flag flags)
    : document_(document), format_(format), flags_(flags), path_(std::move(path)) {}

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

Result<Unit, std::string> Importer::addToScene(Scene *scene, SkinAnimationSystem *anim_sys) {
    resolveFormat();

    if (format_ == MeshFileFormat::GLTF) {
        GLTFParser parser(path_);
        GLTFSceneAdaptor adaptor(parser.data(), document_);
        return adaptor.addToScene(scene, anim_sys);
    }
    if (format_ == MeshFileFormat::OBJ) {
        auto obj = std::make_shared<Object>();
        auto loaded = ObjectLoader(path_).loadMeshComponents(*obj, document_);
        if (!loaded) {
            return Err(std::move(loaded).unwrap_err());
        }
        scene->addObject(obj);
        return Ok(unit);
    }
    Assimp::Importer importer;
    const aiScene *ai_scene = importer.ReadFile(path_.string().c_str(), assimpFlags(flags_));
    if (ai_scene == nullptr || ai_scene->mRootNode == nullptr) {
        return Err(std::string(importer.GetErrorString()));
    }
    return AssimpSceneAdaptor(ai_scene, path_, document_).addToScene(scene);
}

Result<Unit, std::string> Importer::operator>>(std::vector<std::shared_ptr<Object>> &objects) {
    resolveFormat();

    if (format_ == MeshFileFormat::OBJ) {
        if (objects.empty()) {
            objects.emplace_back(std::make_shared<Object>());
        }
        auto loaded = ObjectLoader(path_).loadMeshComponents(*objects[0], document_);
        if (!loaded) {
            return Err(std::move(loaded).unwrap_err());
        }
        return Ok(unit);
    }
    if (format_ == MeshFileFormat::GLTF) {
        return Err("glTF files load through Importer::addToScene, which keeps their node tree: " + path_.string());
    }
    Assimp::Importer importer;
    const aiScene *ai_scene = importer.ReadFile(path_.string().c_str(), assimpFlags(flags_));
    if (ai_scene == nullptr || ai_scene->mRootNode == nullptr) {
        return Err(std::string(importer.GetErrorString()));
    }
    return AssimpSceneAdaptor(ai_scene, path_, document_).buildObjects(objects);
}

} // namespace vernon
