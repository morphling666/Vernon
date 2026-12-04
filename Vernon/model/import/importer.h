#ifndef VERNON_IMPORTER_H
#define VERNON_IMPORTER_H

#include "model/import/imported_scene.h"

#include <filesystem>

namespace vernon {

/// Reads a model file by its extension: .gltf and .glb through `GLTFImporter`, .obj through `importObj`.
/// Other authoring formats (e.g. .fbx, .dae, .stl, .ply) must be imported offline via `python -m engine.assets import`.
Result<ImportedScene, std::string> importFile(const std::filesystem::path &path);

} // namespace vernon

#endif
