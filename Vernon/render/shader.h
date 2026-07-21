#ifndef VERNON_RENDER_SHADER_H
#define VERNON_RENDER_SHADER_H

#include "backends/OpenGL/opengl_impl.h"
#include "utils/common.hpp"
#include "utils/result.hpp"

#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace vernon {
namespace render {

enum class UniformType : u8 {
    Matrix4,
    Matrix3,
    Matrix2,
    Vector4,
    Vector3,
    Vector2,
    Float,
    Int,
    Sampler2D,
    Sampler3D,
    SamplerBuffer
};

using FeatureId = u32;

class ShaderFeatureSet {
public:
    void add(FeatureId id) { ids_.insert(id); }
    void remove(FeatureId id) { ids_.erase(id); }
    bool has(FeatureId id) const { return ids_.count(id); }
    bool empty() const { return ids_.empty(); }

    ShaderFeatureSet operator|(const ShaderFeatureSet &other) const {
        ShaderFeatureSet result = *this;
        result.ids_.insert(other.ids_.begin(), other.ids_.end());
        return result;
    }

    ShaderFeatureSet &operator|=(const ShaderFeatureSet &other) {
        ids_.insert(other.ids_.begin(), other.ids_.end());
        return *this;
    }

    size_t hash() const {
        size_t h = 0;
        for (FeatureId id : ids_) {
            hashCombine(h, id);
        }
        return h;
    }

    bool operator==(const ShaderFeatureSet &other) const { return ids_ == other.ids_; }
    bool operator<(const ShaderFeatureSet &other) const { return ids_ < other.ids_; }

    const std::set<FeatureId> &ids() const { return ids_; }

private:
    std::set<FeatureId> ids_;
};

class Shader {
public:
    Shader() {}
    Shader(const Shader &shader);
    Shader &operator=(const Shader &shader);
    GLuint getProgramID();
    void shaderInit(const std::string &vert, const std::string &frag);
    Result<Unit, std::string> shaderInitSource(const std::string &vertex_source, const std::string &fragment_source);
    void shaderBind();
    void shaderRelease();
    void shaderDelete();
    static void releaseResource(GLuint program_id);
    void SetUniformLocation(const void *value, UniformType type, size_t count, const std::string &name);
    void bindUniformBlock(const std::string &name);
    int allocateSamplerID();
    ~Shader();

private:
    std::optional<GLuint> shader_program_id;
    std::unordered_set<int> sampler_id;
};

class ShaderLibrary {
public:
    ShaderLibrary();

    // --- Shader management (existing) ---
    bool hasShader(const std::string &name) const { return shaders_.count(name); }
    void registerShader(const std::string &name, const Shader &shader);
    Result<Unit, std::string> registerShaderSource(const std::string &name, const std::string &vertex_source,
                                                   const std::string &fragment_source);
    Shader &getShaderByName(const std::string &name);

    // --- Feature registration ---
    FeatureId registerFeature(const std::string &name) {
        auto it = feature_name_to_id_.find(name);
        if (it != feature_name_to_id_.end())
            return it->second;
        FeatureId id = next_feature_id_++;
        feature_name_to_id_[name] = id;
        feature_id_to_name_[id] = name;
        return id;
    }

    FeatureId getFeatureId(const std::string &name) const { return feature_name_to_id_.at(name); }

    const std::string &getFeatureName(FeatureId id) const { return feature_id_to_name_.at(id); }

    bool hasFeature(const std::string &name) const { return feature_name_to_id_.count(name); }

private:
    std::unordered_map<std::string, Shader> shaders_;
    FeatureId next_feature_id_{0};
    std::unordered_map<std::string, FeatureId> feature_name_to_id_;
    std::unordered_map<FeatureId, std::string> feature_id_to_name_;
};

} // namespace render
} // namespace vernon

#endif
