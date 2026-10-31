#ifndef VERNON_OBJECT_LOADER_H
#define VERNON_OBJECT_LOADER_H

#include "model/import/imported_scene.h"

#include <filesystem>
#include <unordered_map>

namespace vernon {

/// The Phong materials of a .mtl file by name, as lit dielectrics.
std::unordered_map<std::string, ImportedMaterial> loadMtlMaterials(const std::filesystem::path &mtl_path);

/// A .obj file as one node named after the file, with a renderer per `o` block that has faces. Each `usemtl` material
/// is a slot named after it; a face before any is in an unnamed slot without material.
Result<ImportedScene, std::string> importObj(const std::filesystem::path &path);

} // namespace vernon

#endif
