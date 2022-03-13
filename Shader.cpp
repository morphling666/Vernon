#include "Shader.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
using namespace std;

void Shader::shaderInit(QString &vert, QString &frag) {
    bool success = shader.addShaderFromSourceFile(QOpenGLShader::Vertex, vert);
    if (!success) {
        qDebug() << "shaderProgram addShaderFromSourceFile failed!"
                 << shader.log();
        return;
    }

    success = shader.addShaderFromSourceFile(QOpenGLShader::Fragment, frag);
    if (!success) {
        qDebug() << "shaderProgram addShaderFromSourceFile failed!"
                 << shader.log();
        return;
    }

    success = shader.link();
    if (!success) {
        qDebug() << "shaderProgram link failed!" << shader.log();
    }
}

void Shader::shaderBind() { shader.bind(); }

void Shader::shaderRelease() { shader.release(); }

void Shader::SetUniformLocation(void *value, uniformType type, size_t count,
                                const char *name) {
    GLuint loc = glGetUniformLocation(shader.programId(), name);
    if (type == MATRIX4x4) {
        glUniformMatrix4fv(loc, count, GL_FALSE,
                           static_cast<const GLfloat *>(value));
    } else if (type == VECTOR3) {
        glUniform3fv(loc, count, static_cast<const GLfloat *>(value));
    } else if (type == SCALE) {
        glUniform1fv(loc, count, static_cast<const GLfloat *>(value));
    }
}
