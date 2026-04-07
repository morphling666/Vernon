#ifndef VERNON_IMPORTER_H
#define VERNON_IMPORTER_H

#include "utils/result.hpp"
#include <filesystem>

namespace vernon {

class Object;
class Scene;
class SkinAnimationSystem;

enum class MeshFileFormat { AUTO, OBJ, GLTF, STL, DAE, FBX };

/// Unified entry point for loading 3D assets from any supported format.
/// Dispatches to format-specific adaptors:
///   .gltf/.glb  -> GLTFParser + GLTFSceneAdaptor
///   .obj        -> ObjectLoader (legacy)
///   others      -> Assimp::Importer + AssimpSceneAdaptor
class Importer {
public:
    enum MeshKind { NonDeformableKind, DeformableKind, EditableKind };
    enum Flag { Triangulate = 1, FlipUV = 2 };

    Importer(std::filesystem::path path, MeshKind kind = DeformableKind, MeshFileFormat format = MeshFileFormat::AUTO,
             Flag flags = Triangulate);

    /// Unified entry point: load the file and add all objects to the scene.
    /// For GLTF, optionally processes skeleton and animation data.
    void addToScene(Scene *scene, SkinAnimationSystem *anim_sys = nullptr);

    /// Legacy flat-vector interface (does not use Scene graph for non-GLTF).
    Result<bool, std::string> operator>>(std::vector<std::shared_ptr<Object>> &objects);

private:
    void resolveFormat();

    MeshKind kind_;
    MeshFileFormat format_;
    Flag flags_;
    std::filesystem::path path_;
};

} // namespace vernon

#endif
