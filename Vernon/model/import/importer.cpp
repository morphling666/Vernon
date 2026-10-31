#include "importer.h"
#include "model/import/assimp_import.h"
#include "model/import/gltf_import.h"
#include "object_loader.h"

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>

namespace vernon {

Result<ImportedScene, std::string> importFile(const std::filesystem::path &path) {
    const std::filesystem::path extension = path.extension();
    if (extension == ".gltf" || extension == ".glb") {
        return GLTFParser::parse(path).and_then([](const GLTFData &data) { return GLTFImporter(data).import(); });
    }
    if (extension == ".obj") {
        return importObj(path);
    }
    Assimp::Importer importer;
    const aiScene *ai_scene = importer.ReadFile(
        path.string().c_str(), aiProcess_GenNormals | aiProcess_JoinIdenticalVertices | aiProcess_Triangulate);
    if (ai_scene == nullptr || ai_scene->mRootNode == nullptr) {
        return Err(path.string() + ": " + importer.GetErrorString());
    }
    return importAssimpScene(*ai_scene, path);
}

} // namespace vernon
