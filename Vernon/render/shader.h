#ifndef SHADER_H
#define SHADER_H

#include "backends/OpenGL/opengl_impl.h"
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon {
namespace render {

enum UniformType { MATRIX4x4, MATRIX3x3, VECTOR4, VECTOR3, VECTOR2, SCALAR_FLOAT, SCALAR_INT, SAMPLER2D };

class Shader {
public:
    Shader() {}
    Shader(const Shader &shader);
    Shader &operator=(const Shader &shader);
    GLuint getProgramID();
    void shaderInit(const std::string &vert, const std::string &frag);
    void shaderBind();
    void shaderRelease();
    void shaderDelete();
    static void releaseResource(GLuint program_id);
    void SetUniformLocation(const void *value, UniformType type, size_t count, const std::string &name);
    void bindUniformBlock(const std::string &name);
    int allocateSamplerID();
    ~Shader();

private:
#ifdef USE_QT_BACKEDN
    OpenGLShaderProgram shader;
#else
    std::optional<GLuint> shader_program_id;
#endif
    std::unordered_set<int> sampler_id;
};

class ShaderLibrary {
public:
    ShaderLibrary();
    bool hasShader(const std::string &name) const { return shaders.count(name); }
    void registerShader(const std::string &name, const Shader &shader);
    Shader &getShaderByName(const std::string &name);

private:
    std::unordered_map<std::string, Shader> shaders;
};

} // namespace render
} // namespace vernon

#endif
