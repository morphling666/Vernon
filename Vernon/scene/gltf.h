#ifndef GLTF_H
#define GLTF_H

#include "animation/animation.h"
#include "scene/scene.h"
#include <Eigen/Eigen>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>

namespace vernon {

struct GLTFScene {
    std::string name;
    std::vector<int> nodes_index;
};

struct GLTFNode {
    std::string name;
    std::vector<int> children;
    Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
    Eigen::Vector3d scale{Eigen::Vector3d::Ones()};
    Eigen::Matrix4d transform{Eigen::Matrix4d::Identity()};
    int mesh_index{-1};
    int skin{-1};
};

struct TextureInfo {
    int index{-1};
    int texCoord{0};
};

struct PBRMetallicRoughness {
    TextureInfo baseColorTexture;
    TextureInfo metallicRoughnessTexture;
    Eigen::Vector4f baseColorFactor{Eigen::Vector4f::Ones()};
    double metallicFactor{1.0};
    double roughnessFactor{1.0};
};

struct NormalTextureInfo : public TextureInfo {
    float scale{1.0};
};

struct OcclusionTextureInfo : public TextureInfo {
    float strength{1.0};
};

enum AlphaModeType { OPAQUE_MODE, MASK_MODE, BLEND_MODE };

struct GLTFMaterial {
    std::string name;
    PBRMetallicRoughness pbrMetallicRoughness;
    NormalTextureInfo normalTexture;
    OcclusionTextureInfo occlusionTexture;
    TextureInfo emissiveTexture;
    Eigen::Vector3f emissiveFactor{Eigen::Vector3f::Zero()};
    AlphaModeType alphaMode{OPAQUE_MODE};
    float alphaCutoff{0.5};
    bool doubleSided{false};
};

struct Attribute {
    int POSITION;
    int NORMAL{-1};
    int TANGENT{-1};
    std::vector<int> TEXCOORD;
    std::vector<int> COLOR;
    std::vector<int> JOINTS;
    std::vector<int> WEIGHTS;
};

struct GLTFPrimitive {
    Attribute attributes;
    int indices;
    int material{-1};
    /* smae as OpenGL Draw
     0 POINTS
     1 LINES
     2 LINE_LOOP
     3 LINE_STRIP
     4 TRIANGLES
     5 TRIANGLE_STRIP
     6 TRIANGLE_FAN */
    GLenum mode;
};

struct GLTFMesh {
    std::string name;
    std::vector<GLTFPrimitive> primitives;
    std::vector<float> weights;
};

struct GLTFTexture {
    int sampler;
    int source;
};

struct GLTFImage {
    int bufferView{-1};
    render::ImageType mimeType;
    std::string name;
    std::string uri;
};

enum AccessorDataType { SCALAR, VEC2, VEC3, VEC4, MAT2, MAT3, MAT4 };
enum AccessorComponentType { BYTE, UNSIGNED_BYTE, SHORT, UNSIGNED_SHORT, UNSIGNED_INT, FLOAT };

struct GLTFAccessor {
    int bufferView;
    AccessorComponentType componentType;
    int count;
    Eigen::MatrixXd max_value;
    Eigen::MatrixXd min_value;
    size_t byteOffset{0};
    AccessorDataType type;
};

struct GLTFBufferView {
    int buffer;
    size_t byteLength;
    size_t byteOffset{0};
    int byteStride{-1}; //-1 means tighly pack
};

struct GLTFSampler {
    std::vector<render::GLTextureParameter> texParams;
};

struct GLTFSkin {
    int inverseBindMatrices;
    std::vector<int> joints;
    int skeleton{-1};
};

struct AnimationChannel {
    int sampler;
    int node = -1;
    std::string path;
};

struct AnimationSampler {
    int input;
    InterpolationType interpolation{InterpolationType::Linear};
    int output;
};

struct GLTFAnimation {
    std::vector<AnimationChannel> channels;
    std::vector<AnimationSampler> samplers;
    std::string name;
};

// gltf format details see
// https://www.khronos.org/registry/glTF/specs/2.0/glTF-2.0.html#glb-file-format-specification

#define GLTF_MAGIC_NUMBER 0x46546C67 // ascii "glTF"
#define GLTF_CHUNK_JSON_TYPE 0x4E4F534A
#define GLTF_CHUNK_BIN_TYPE 0x004E4942

struct GLTFHeader {
    uint32_t magic;
    uint32_t version;
    uint32_t length;
};

struct GLTFChunk {
    uint32_t chunkLength;
    uint32_t chunkType;
    uint8_t *chunkData;
};

class GLTF {
public:
    GLTF() = default;
    void loadGLTF(const std::filesystem::path &filename);
    void parserBinaryFormat(const std::filesystem::path &filename, std::fstream &gltf);
    void addToScene(Scene *scene);
    void jsonParser(const std::filesystem::path &filename, const nlohmann::json &root);
    void recursiveGLTFNodeHandle(Scene *scene, GLTFNode &nodes, Eigen::Matrix4f &parent_trans);
    void recursiveBuildSkeleton(std::vector<Joint *> &children, int node_index, GLTFNode &node,
                                Eigen::Matrix4f &parent_trans);
    void fillPositionData(int pos_idx, std::unordered_map<VertexId, VertexAttr> &vertex_attr, int primitive_id);
    void fillFaceIndex(int indices_idx, geometry::DeformableMesh *mesh,
                       const std::unordered_map<VertexId, VertexAttr> &vertex_attr, int primitive_id);
    void fillJointData(std::vector<int> &joint_idx, int skin_idx,
                       std::unordered_map<VertexId, VertexAttr> &vertex_attr);
    void fillTexCoordData(std::vector<int> &tex_idx, std::unordered_map<VertexId, VertexAttr> &vertex_attr);
    void fillNormalData(int norm_idx, std::unordered_map<VertexId, VertexAttr> &vertex_attr);
    void fillWeightData(std::vector<int> &weight_idx, std::unordered_map<VertexId, VertexAttr> &vertex_attr);
    void fillSkinData(int skin_idx);
    void fillAnimationSamperInputData(int input_idx, KeyFrame &keyFrame);
    void fillAnimationSamperOutputData(int output_idx, KeyFrame &keyFrame);
    render::Texture2D texture;
    GLTFHeader header;
    std::vector<GLTFScene> gltfScene;
    std::vector<GLTFNode> gltfNode;
    std::vector<GLTFMaterial> gltfMaterial;
    std::unordered_map<int, render::MaterialId> materialIndexToId;
    std::vector<GLTFMesh> gltfMesh;
    std::vector<GLTFAccessor> gltfAccessor;
    std::vector<GLTFTexture> gltfTexture;
    std::vector<GLTFImage> gltfImage;
    std::vector<GLTFSampler> gltfSampler;
    std::vector<GLTFSkin> gltfSkin;
    std::vector<std::unordered_map<int, Joint *>> gltfJoint;
    std::unordered_map<int, Joint *> joints;
    std::unique_ptr<Skeleton> skeleton;
    std::vector<std::unique_ptr<Skeleton>> gltfSkeleton;
    std::vector<GLTFAnimation> gltfAnimation;
    std::vector<KeyFrame> gltfKeyFrame;
    std::vector<GLTFBufferView> gltfBufferView;
    std::vector<std::unique_ptr<std::vector<uint8_t>>> gltfBufferData;
    std::string generator;
    std::string version;
};

} // namespace vernon

#endif
