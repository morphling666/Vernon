#ifndef SHADER_H
#define SHADER_H

#include "utils/utils.h"
#include "utils/vernon_test.h"
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <opencv2/opencv.hpp>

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
    QOpenGLShaderProgram shader;
    std::unordered_set<int> sampler_id;
};

} // namespace Render
} // namespace Vernon

#endif
