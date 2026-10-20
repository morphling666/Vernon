#ifndef VERNON_GLTF_ADAPTOR_H
#define VERNON_GLTF_ADAPTOR_H

#include "animation/skin_animation_system.h"
#include "asset/asset_service.h"
#include "gltf.h"
#include "render/material/asset/surface_material.h"
#include "render/texture/asset/texture_asset.h"
#include "scene/scene.h"
#include <memory>

namespace vernon {

struct AssetsData {
    std::vector<std::pair<std::shared_ptr<Object>, DeformableMeshComponent *>> nodes;
    std::vector<std::shared_ptr<Skeleton>> skeletons;
    std::vector<AnimationClip> clips;
};
/// Builds engine-native objects (Object, Skeleton, SkinComponent, AnimationClip,
/// materials) from a parsed GLTFParser and inserts them into a Scene.
class GLTFSceneAdaptor {
public:
    explicit GLTFSceneAdaptor(const GLTFData &data) : data_(data) {}

    AssetsData buildAssetsData();

    void addToScene(Scene *scene, SkinAnimationSystem *anim_sys = nullptr);

    /// Load only animation clips and remap channels to the existing Skeleton
    /// in anim_sys by matching joint names.
    void addAnimationsToScene(Scene *scene, SkinAnimationSystem *anim_sys, const JointNameResolver *resolver = nullptr);

private:
    const GLTFData &data_;

    /// None for texture id -1, glTF's absent texture.
    Option<render::material::MaterialTexture>
    importTexture(int texture_id, render::TextureContent content = render::TextureContent::Color);
    /// Material id -1 gives glTF's default material.
    MaterialRef importMaterial(int material_id);

    void recursiveNodeHandle(int node_id, Object *parent = nullptr);

    int findClosestCommonRoot(const std::vector<int> &joints) const;
    int findSkinRoot(int skin_idx) const;
    void buildSkinComponent(int skin_idx, DeformableMeshComponent *mesh);

    int fillPositionData(int pos_idx, std::unordered_map<VertexId, VertexAttr> &vertex_attr, VertexId vid_base);
    void fillFaceIndex(int indices_idx, geometry::DeformableMesh *mesh,
                       const std::unordered_map<VertexId, VertexAttr> &vertex_attr, VertexId vid_base,
                       const std::string &mesh_group_name);
    void fillJointData(const std::vector<int> &joint_indices, int skin_idx,
                       std::unordered_map<VertexId, VertexAttr> &vertex_attr, VertexId vid_base);
    void fillTexCoordData(const std::vector<int> &tex_idx, std::unordered_map<VertexId, VertexAttr> &vertex_attr,
                          VertexId vid_base);
    void fillNormalData(int norm_idx, std::unordered_map<VertexId, VertexAttr> &vertex_attr, VertexId vid_base);
    void fillWeightData(const std::vector<int> &weight_idx, std::unordered_map<VertexId, VertexAttr> &vertex_attr,
                        VertexId vid_base);
    void fillSkinInvBindMatrices(int skin_idx);
    void fillAnimationSamperInputData(int input_idx, KeyFrame &keyFrame);
    void fillAnimationSamperOutputData(int output_idx, KeyFrame &keyFrame);

    // Adaptor state (temporary, used during addToScene)
    // {node_id, skin_id}
    std::unordered_map<int, int> skin_map;
    // {skin_id, skin}
    std::unordered_map<int, std::shared_ptr<SkinComponent>> skin_components;
    // {node_id, skins}
    std::unordered_map<int, std::unordered_set<SkinComponent *>> joint_skin_map;
    // {node_id, inv_bind}
    std::unordered_map<int, std::vector<Eigen::Matrix4f>> skin_invbind;
    // {node_id, {obj, mesh}}
    std::unordered_map<int, std::pair<std::shared_ptr<Object>, DeformableMeshComponent *>> node_map;
    // {node_id, node_id}
    std::unordered_map<int, int> node_parent_;
};

} // namespace vernon

#endif
