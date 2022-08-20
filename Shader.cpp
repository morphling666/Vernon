#include "Shader.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
using namespace std;
using namespace cv;

namespace Vernon {

void Shader::shaderInit(const QString &vert, const QString &frag) {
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
    } else if (type == SCALE_FLOAT) {
        glUniform1fv(loc, count, static_cast<const GLfloat *>(value));
    } else if (type == SCALE_INT) {
        glUniform1iv(loc, count, static_cast<const int *>(value));
    }
}

void Shader::bindUniformBlock(const char *name) {
    unsigned int uniformBlockIndex =
        glGetUniformBlockIndex(shader.programId(), name);
    glUniformBlockBinding(shader.programId(), uniformBlockIndex, 0);
}

}
