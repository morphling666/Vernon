#ifndef VERNON_ASSIMP_ADAPTOR_H
#define VERNON_ASSIMP_ADAPTOR_H

#include "scene/scene.h"
#include <filesystem>

struct aiNode;
struct aiScene;
struct aiMesh;
struct aiMaterial;

namespace vernon {

/// Builds engine-native objects (Object, mesh components, materials)
/// from an Assimp aiScene and inserts them into a Scene.
class AssimpSceneAdaptor {
public:
    enum MeshKind { NonDeformableKind, DeformableKind, EditableKind };

    AssimpSceneAdaptor(const aiScene *ai_scene, const std::filesystem::path &base_path, MeshKind kind = DeformableKind);

    void addToScene(Scene *scene);

    /// Build objects into a flat vector (legacy path used by Importer::operator>>)
    void buildObjects(std::vector<std::shared_ptr<Object>> &objects);

private:
    void processNode(Scene *scene, const aiNode *node, Object *parent = nullptr);
    void processNodeFlat(std::vector<std::shared_ptr<Object>> &objects, const aiNode *node, Object *parent = nullptr);

    const aiScene *ai_scene_;
    std::filesystem::path base_path_;
    MeshKind kind_;
    int obj_num_{0};
};

} // namespace vernon

#endif
