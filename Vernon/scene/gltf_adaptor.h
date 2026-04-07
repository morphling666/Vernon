#ifndef VERNON_GLTF_ADAPTOR_H
#define VERNON_GLTF_ADAPTOR_H

#include "animation/skin_animation_system.h"
#include "gltf.h"
#include "scene/scene.h"

namespace vernon {

/// Builds engine-native objects (Object, Skeleton, SkinComponent, AnimationClip,
/// materials) from a parsed GLTFParser and inserts them into a Scene.
class GLTFSceneAdaptor {
public:
    explicit GLTFSceneAdaptor(const GLTFData &data) : data_(data) {}

    void addToScene(Scene *scene, SkinAnimationSystem *anim_sys = nullptr);

    /// Load only animation clips and remap channels to the existing Skeleton
    /// in anim_sys by matching joint names.
    void addAnimationsToScene(Scene *scene, SkinAnimationSystem *anim_sys, const JointNameResolver *resolver = nullptr);

private:
    const GLTFData &data_;

    void recursiveNodeHandle(Scene *scene, int node_id, Object *parent = nullptr);

    void buildNodeParentMap();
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
    std::unordered_map<int, render::MaterialId> materialIndexToId;
    std::unordered_map<int, int> skin_map;
    std::unordered_map<int, std::shared_ptr<SkinComponent>> skin_components;
    std::unordered_map<int, std::unordered_set<SkinComponent *>> joint_skin_map;
    std::unordered_map<int, std::vector<Eigen::Matrix4f>> skin_invbind;
    std::unordered_map<int, std::pair<Object *, DeformableMeshComponent *>> node_map;
    std::unordered_map<int, int> node_parent_;
};

} // namespace vernon

#endif
