#ifndef VERNON_OBJECT_LOADER_H
#define VERNON_OBJECT_LOADER_H

#include "object.h"
#include <filesystem>

namespace vernon {

/// The Phong materials of a .mtl file by name, as lit dielectrics.
std::unordered_map<std::string, MaterialRef> loadMtlMaterials(const std::filesystem::path &mtl_path);

/// \brief .obj file loader
class ObjectLoader {
public:
    ObjectLoader(std::filesystem::path file_path);
    /// A mesh component on `object` per `o` block that has faces. Each `usemtl` material is a slot named after it; a
    /// face before any is in an unnamed slot without material.
    Result<std::vector<MeshComponent *>, std::string> loadMeshComponents(Object &object,
                                                                         MeshDocument document = MeshDocument::Drop);

private:
    std::filesystem::path path_;
};

} // namespace vernon

#endif
