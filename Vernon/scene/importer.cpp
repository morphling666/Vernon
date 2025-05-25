#include "importer.h"

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>

namespace vernon {

Result<bool, std::string> Importer::load(const std::string &path) {
    Assimp::Importer importer;

    // 通用后处理标志
    const unsigned int flags =
        aiProcess_Triangulate | aiProcess_GenNormals | aiProcess_FlipUVs | aiProcess_JoinIdenticalVertices;

    // 加载模型（自动适配格式）
    const aiScene *scene = importer.ReadFile(path, flags);
    if (!scene || !scene->mRootNode) {
        return Err<std::string>(importer.GetErrorString());
    }

    // 通用数据提取逻辑
    for (unsigned int i = 0; i < scene->mNumMeshes; i++) {
        const aiMesh *mesh = scene->mMeshes[i];
        // 提取顶点、法线、UV、索引等（略）
    }

    // 处理材质（如果需要）
    if (scene->HasMaterials()) {
        for (unsigned int i = 0; i < scene->mNumMaterials; i++) {
            const aiMaterial *mat = scene->mMaterials[i];
            // 提取材质属性（略）
        }
    }

    return Ok(true);
}

} // namespace vernon