#ifndef SHADER_H
#define SHADER_H

#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <opencv2/opencv.hpp>
#include "utils/vernon_test.h"

namespace Vernon {

enum UniformType {
    MATRIX4x4,
    MATRIX3x3,
    VECTOR4,
    VECTOR3,
    SCALE_FLOAT,
    SCALE_INT
};

class Shader {
public:
    Shader() {}
    void shaderInit(const std::string &vert, const std::string &frag);
    void shaderBind();
    void shaderRelease();
    void shaderDelete();
    void SetUniformLocation(void *value, UniformType type, size_t count,
                            const std::string &name);
    void bindUniformBlock(const std::string &name);
    ~Shader();
private:
    QOpenGLShaderProgram shader;
};

}

#endif
