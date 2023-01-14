#include "Shader.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
using namespace std;
using namespace cv;

namespace Vernon {

void Shader::shaderInit(const string &vert, const string &frag) {
    bool success = shader.addShaderFromSourceFile(QOpenGLShader::Vertex, QString(vert.c_str()));
    if (!success) {
        VERNON_LOG(ERROR) << "shaderProgram addShaderFromSourceFile failed!" << shader.log().toStdString() << endl;
        return;
    }

    success = shader.addShaderFromSourceFile(QOpenGLShader::Fragment, QString(frag.c_str()));
    if (!success) {
        VERNON_LOG(ERROR) << "shaderProgram addShaderFromSourceFile failed!" << shader.log().toStdString() << endl;
        return;
    }

    success = shader.link();
    if (!success) {
        VERNON_LOG(ERROR) << "shaderProgram link failed!" << shader.log().toStdString() << endl;
    }
}

GLuint Shader::getProgramID() {
    return shader.programId();
}

void Shader::shaderBind() { shader.bind(); }

void Shader::shaderRelease() {
    sampler_id.clear();
    shader.release();
}

void Shader::shaderDelete() {
    shader.removeAllShaders();
}

void Shader::SetUniformLocation(void *value, UniformType type, size_t count,
                                const std::string &name) {
    GLuint loc = glGetUniformLocation(shader.programId(), name.c_str());
    if (type == MATRIX4x4) {
        glUniformMatrix4fv(loc, count, GL_FALSE,
                           static_cast<const GLfloat *>(value));
    } else if (type == VECTOR4) {
        glUniform4fv(loc, count, static_cast<const GLfloat *>(value));
    } else if (type == VECTOR3) {
        glUniform3fv(loc, count, static_cast<const GLfloat *>(value));
    } else if (type == VECTOR2) {
        glUniform2fv(loc, count, static_cast<const GLfloat *>(value));
    } else if (type == SCALE_FLOAT) {
        glUniform1fv(loc, count, static_cast<const GLfloat *>(value));
    } else if (type == SCALE_INT) {
        glUniform1iv(loc, count, static_cast<const int *>(value));
    } else if (type == SAMPLER2D) {
        glUniform1iv(loc, count, static_cast<const int *>(value));
    }
}

void Shader::bindUniformBlock(const std::string &name) {
    unsigned int uniformBlockIndex =
        glGetUniformBlockIndex(shader.programId(), name.c_str());
    glUniformBlockBinding(shader.programId(), uniformBlockIndex, 0);
}

int Shader::allocateSamplerID() {
    int id = firstMissingNonNegative(sampler_id);
    sampler_id.insert(id);
    return id;
}

Shader::~Shader() {
    shader.removeAllShaders();
}

}
