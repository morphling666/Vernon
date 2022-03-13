#ifndef SHADER_H
#define SHADER_H
//#include <GL/glew.h>
//#include <GLFW/glfw3.h>
//#include <glad/glad.h>
//#include <opencv2/opencv.hpp>
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>

enum uniformType { MATRIX4x4, MATRIX3x3, VECTOR4, VECTOR3, SCALE };

class Shader {
public:
    Shader() {}
    void shaderInit(QString &vert, QString &frag);
    void shaderBind();
    void shaderRelease();
    void SetUniformLocation(void *value, uniformType type, size_t count,
                            const char *name);

private:
    QOpenGLShaderProgram shader;
};

#endif
