#ifndef VERNON_ASSIMP_ADAPTOR_H
#define VERNON_ASSIMP_ADAPTOR_H

#include "model/import/imported_scene.h"

#include <filesystem>

struct aiScene;

namespace vernon {

/// The nodes under the root of an Assimp scene, each with a renderer per mesh. `base_path` is the file the scene was
/// read from, which texture paths are relative to.
Result<ImportedScene, std::string> importAssimpScene(const aiScene &ai_scene, const std::filesystem::path &base_path);

} // namespace vernon

#endif
