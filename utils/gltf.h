#ifndef GLTF_H
#define GLTF_H

//#include "material/material.h"
//#include "texture.h"
//#include "basic_shape/mesh/mesh.h"
#include "Scene.h"
#include "base64.h"
#include <eigen3/Eigen/Eigen>
#include <fstream>
#include <json/json.h>
#include <string>

struct GLTFScene {
    GLTFScene();
    GLTFScene(const GLTFScene &gs);
    GLTFScene &operator=(const GLTFScene &gs);
    std::string name;
    std::vector<int> nodes_index;
};

struct GLTFNode {
    GLTFNode();
    GLTFNode(const GLTFNode &sn);
    GLTFNode &operator=(const GLTFNode &sn);
    std::string name;
    Eigen::Quaterniond rotation;
    Eigen::Vector3d translation;
    Eigen::Vector3d scale;
    std::vector<int> children;
    int mesh_index = -1;
};

struct BaseColorTexture {
    int index = -1;
};

struct PBRMetallicRoughness {
    PBRMetallicRoughness();
    PBRMetallicRoughness(const PBRMetallicRoughness &pmr);
    PBRMetallicRoughness &operator=(const PBRMetallicRoughness &pmr);
    BaseColorTexture baseColorTexture;
    Eigen::Vector4f baseColorFactor;
    double metallicFactor;
    double roughnessFactor;
};

struct NormalTexture {
    int index = -1;
};

struct GLTFMaterial {
    GLTFMaterial();
    GLTFMaterial(const GLTFMaterial &gm);
    GLTFMaterial &operator=(const GLTFMaterial &gm);
    bool doubleSided;
    std::string name;
    NormalTexture normalTexture;
    PBRMetallicRoughness pbrMetallicRoughness;
};

struct Attribute {
    int POSITION;
    int NORMAL;
    int TEXCOORD_0;
};

struct Primitive {
    Attribute attributes;
    int indices;
    int material;
    GLenum mode;
};

struct GLTFMesh {
    GLTFMesh();
    GLTFMesh(const GLTFMesh &gm);
    GLTFMesh &operator=(const GLTFMesh &gm);
    std::string name;
    std::vector<Primitive> primitives;
};

struct GLTFTexture {
    GLTFTexture();
    GLTFTexture(const GLTFTexture &gt);
    GLTFTexture &operator=(const GLTFTexture &gt);
    int sampler;
    int source;
};

// enum ImageType { IMAGE_JPEG, IMAGE_PNG };

struct GLTFImage {
    int bufferView = -1;
    ImageType mimeType;
    std::string name;
    std::string uri = "";
};

enum AccessorDataType { SCALAR, VEC2, VEC3, VEC4, MAT2, MAT3, MAT4 };
enum AccessorComponentType {
    BYTE,
    UNSIGNED_BYTE,
    SHORT,
    UNSIGNED_SHORT,
    UNSIGNED_INT,
    FLOAT
};

struct GLTFAccessor {
    GLTFAccessor();
    GLTFAccessor(const GLTFAccessor &ga);
    GLTFAccessor &operator=(const GLTFAccessor &ga);
    int bufferView;
    AccessorComponentType componentType;
    int count;
    Eigen::Vector3d max_value;
    Eigen::Vector3d min_value;
    AccessorDataType type;
};

struct GLTFBufferView {
    int buffer;
    size_t byteLength;
    size_t byteOffset;
};

struct GLTFSampler {
    GLTFSampler();
    GLTFSampler(const GLTFSampler &gs);
    GLTFSampler &operator=(const GLTFSampler &gs);
    std::vector<std::pair<GLenum, GLuint>> texParams;
    //    GLenum texPname;
    //    GLint texParam;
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
    GLTF();
    void loadGLTF(std::string &filename);
    void parserBinaryFormat(std::string &filename, std::fstream &gltf);
    void addToScene(Scene *sc);
    void jsonParser(std::string &filename, Json::Value &root);
    void recursiveGLTFNodeHandle(Scene *sc, GLTFNode &nodes);
    Texture texture;
    GLTFHeader header;
    std::vector<GLTFScene> gltfScene;
    std::vector<GLTFNode> gltfNode;
    std::vector<GLTFMaterial> gltfMaterial;
    std::vector<GLTFMesh> gltfMesh;
    std::vector<GLTFAccessor> gltfAccessor;
    std::vector<GLTFTexture> gltfTexture;
    std::vector<GLTFImage> gltfImage;
    std::vector<GLTFSampler> gltfSampler;
    std::vector<GLTFBufferView> gltfBufferView;
    std::vector<std::unique_ptr<std::vector<uint8_t>>> gltfBufferData;
    std::string generator;
    std::string version;
};

#endif
