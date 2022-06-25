#ifndef SHADER_H
#define SHADER_H

#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <opencv2/opencv.hpp>

enum uniformType {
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
    void shaderInit(QString &vert, QString &frag);
    void shaderBind();
    void shaderRelease();
    void SetUniformLocation(void *value, uniformType type, size_t count,
                            const char *name);
    GLuint loadTexture(GLenum texTarget, std::string &name);
    void bindTexture(GLenum tex, GLuint texId);
    void bindUniformBlock(const char *name);

private:
    QOpenGLShaderProgram shader;
};

GLuint loadTexture(GLenum texTarget, std::string &name);

#endif
