#ifndef GLTF_H
#define GLTF_H

#include "animation/animation.h"
#include "render/texture/texture.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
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

enum class GLTFTransformKind : uint8_t { TRS, Matrix };

struct GLTFNode {
    std::string name;
    std::vector<int> children;
    // default use trs
    GLTFTransformKind kind{GLTFTransformKind::TRS};
    // {"translation","rotation","scale"} or "matrix"
    Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
    Eigen::Vector3d scale{Eigen::Vector3d::Ones()};
    Eigen::Matrix4d transform{Eigen::Matrix4d::Identity()};
    // The weights of the instantiated morph target. The number of array elements MUST match the number of morph targets
    // of the referenced mesh. When defined, mesh MUST also be defined.
    Eigen::VectorXd weights;
    int mesh_index{-1};
    int camera{-1};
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

/// \brief KHR_materials_clearcoat
/// \see https://www.khronos.org/registry/glTF/specs/2.0/glTF-2.0.html#KHR_materials_clearcoat
struct ClearcoatInfo {
    float clearcoatFactor{0.0f};
    float clearcoatRoughnessFactor{0.0f};
    TextureInfo clearcoatTexture;
    NormalTextureInfo clearcoatNormalTexture;
};

/// \brief KHR_materials_transmission
/// \see https://www.khronos.org/registry/glTF/specs/2.0/glTF-2.0.html#KHR_materials_transmission
struct TransmissionInfo {
    float transmissionFactor{0.0f};
    TextureInfo transmissionTexture; // index of the texture
};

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
    // extras.vernon_material: the engine material the import derives this one from; empty for the default.
    std::string vernonMaterial;
    // KHR extensions
    ClearcoatInfo clearcoat;
    TransmissionInfo transmission;
};

struct Attribute {
    int POSITION{-1};
    int NORMAL{-1};
    int TANGENT{-1};
    std::vector<int> TEXCOORD;
    std::vector<int> COLOR;
    std::vector<int> JOINTS;
    std::vector<int> WEIGHTS;
};

struct GLTFPrimitive {
    Attribute attributes;
    /// -1 when the vertices draw in order.
    int indices{-1};
    int material{-1};
    /* smae as OpenGL Draw
     0 POINTS
     1 LINES
     2 LINE_LOOP
     3 LINE_STRIP
     4 TRIANGLES
     5 TRIANGLE_STRIP
     6 TRIANGLE_FAN */
    u32 mode{4};
};

struct GLTFMesh {
    std::string name;
    std::vector<GLTFPrimitive> primitives;
    std::vector<float> weights;
};

struct GLTFTexture {
    int sampler{-1};
    int source{-1};
};

enum class GLTFImageType : u8 { Raw, Jpeg, Png };

struct GLTFImage {
    int bufferView{-1};
    GLTFImageType mimeType{GLTFImageType::Raw};
    std::string name;
    std::string uri;
};

enum AccessorDataType { SCALAR, VEC2, VEC3, VEC4, MAT2, MAT3, MAT4 };
enum AccessorComponentType { BYTE, UNSIGNED_BYTE, SHORT, UNSIGNED_SHORT, UNSIGNED_INT, FLOAT };

struct GLTFAccessor {
    /// -1 when every element is zero.
    int bufferView{-1};
    AccessorComponentType componentType;
    /// Integer components stand for [0, 1], or [-1, 1] when signed.
    bool normalized{false};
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
    render::SamplerDescriptor2D descriptor;
};

struct GLTFSkin {
    int inverseBindMatrices{-1};
    int skeleton{-1};
    std::vector<int> joints;
    std::string name;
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

/// All parsed data from a .gltf / .glb file.
struct GLTFData {
    GLTFHeader header{};
    std::vector<GLTFScene> gltfScene;
    std::vector<GLTFNode> gltfNode;
    std::vector<GLTFMaterial> gltfMaterial;
    std::vector<GLTFMesh> gltfMesh;
    std::vector<GLTFAccessor> gltfAccessor;
    std::vector<GLTFTexture> gltfTexture;
    std::vector<GLTFImage> gltfImage;
    std::vector<GLTFSampler> gltfSampler;
    std::vector<GLTFSkin> gltfSkin;
    std::vector<GLTFAnimation> gltfAnimation;
    std::vector<GLTFBufferView> gltfBufferView;
    std::vector<std::vector<u8>> gltfBufferData;
    std::string generator;
    std::string version;
};

/// Parses .gltf / .glb files into GLTFData.
/// Does not build engine-native objects -- use GLTFImporter for that.
class GLTFParser {
public:
    /// The file's contents; a file that cannot be opened or parsed, or whose buffers cannot be read, is an error.
    static Result<GLTFData, std::string> parse(const std::filesystem::path &filename);

private:
    explicit GLTFParser(const std::filesystem::path &filename);

    void parseBinaryFormat(const std::filesystem::path &filename, std::fstream &stream);
    void parseJson(const std::filesystem::path &filename, const nlohmann::json &root);

    GLTFData data_;
    Option<std::string> error_;
};

} // namespace vernon

#endif
