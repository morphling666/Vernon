#include "Shader.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
using namespace std;
using namespace cv;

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

GLuint Shader::loadTexture(GLenum texTarget, string &name) {
    Mat img = imread(name, IMREAD_COLOR);
    cvtColor(img, img, COLOR_BGR2RGB);
    GLsizei width = img.cols;
    GLsizei height = img.rows;
    for (int i = 0; i < height / 2; ++i) {
        Mat tmp = img.row(i).clone();
        img.row(i) = img.row(height - 1 - i) + 0;
        img.row(height - 1 - i) = tmp + 0;
    }
    GLint curTexId;
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &curTexId);
    // cout<<"prev="<<curTexId<<endl;
    GLuint textureId;
    glGenTextures(1, &textureId);
    glBindTexture(texTarget, textureId);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER,
                    GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    glTexImage2D(texTarget, 0, GL_RGB, width, height, 0, GL_RGB,
                 GL_UNSIGNED_BYTE, img.data);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(texTarget, curTexId);
    return textureId;
}

void Shader::bindTexture(GLenum tex, GLuint texId) {
    glActiveTexture(tex);
    glBindTexture(GL_TEXTURE_2D, texId);
}

GLuint loadTexture(GLenum texTarget, string &name) {
    Mat img = imread(name, IMREAD_COLOR);
    cvtColor(img, img, COLOR_BGR2RGB);
    GLsizei width = img.cols;
    GLsizei height = img.rows;
    for (int i = 0; i < height / 2; ++i) {
        Mat tmp = img.row(i).clone();
        img.row(i) = img.row(height - 1 - i) + 0;
        img.row(height - 1 - i) = tmp + 0;
    }
    GLuint textureId;
    glGenTextures(1, &textureId);
    glBindTexture(texTarget, textureId);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER,
                    GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(texTarget, 0, GL_RGB, width, height, 0, GL_RGB,
                 GL_UNSIGNED_BYTE, img.data);
    glGenerateMipmap(GL_TEXTURE_2D);
    return textureId;
}
