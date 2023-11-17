#ifndef SHADER_H
#define SHADER_H

#include "backends/vernon_impl_qt.h"
#include <unordered_set>

namespace Vernon {
namespace Render {

enum UniformType { MATRIX4x4, MATRIX3x3, VECTOR4, VECTOR3, VECTOR2, SCALAR_FLOAT, SCALAR_INT, SAMPLER2D };

class Shader {
public:
    Shader() {}
    GLuint getProgramID();
    void shaderInit(const std::string &vert, const std::string &frag);
    void shaderBind();
    void shaderRelease();
    void shaderDelete();
    void SetUniformLocation(void *value, UniformType type, size_t count, const std::string &name);
    void bindUniformBlock(const std::string &name);
    int allocateSamplerID();
    ~Shader();

private:
    VernonOpenGLShaderProgram shader;
    std::unordered_set<int> sampler_id;
};

} // namespace Render
} // namespace Vernon

#endif
