#include "Shader.h"
#include "logger/logger.h"
#include "utils/utils.h"

#include <string>

namespace Vernon {
namespace Render {

void Shader::shaderInit(const std::string &vert, const std::string &frag) {
    bool success = shader.addShaderFromSourceFile(QOpenGLShader::Vertex, QString(vert.c_str()));
    if (!success) {
        VernonLogging.getLogger("Shader").VError("Vertex Shader add failed!, {}", shader.log().toStdString());
        return;
    }

    success = shader.addShaderFromSourceFile(QOpenGLShader::Fragment, QString(frag.c_str()));
    if (!success) {
        VernonLogging.getLogger("Shader").VError("Fragment Shader add failed!, {}", shader.log().toStdString());
        return;
    }

    success = shader.link();
    if (!success) {
        VernonLogging.getLogger("Shader").VError("Shader link failed!, {}", shader.log().toStdString());
    }
}

GLuint Shader::getProgramID() { return shader.programId(); }

void Shader::shaderBind() { shader.bind(); }

void Shader::shaderRelease() {
    sampler_id.clear();
    shader.release();
}

void Shader::shaderDelete() { shader.removeAllShaders(); }

void Shader::SetUniformLocation(void *value, UniformType type, size_t count, const std::string &name) {
    GLuint loc = VernonOpenGLBackend.glGetUniformLocation(shader.programId(), name.c_str());
    if (type == MATRIX4x4) {
        VernonOpenGLBackend.glUniformMatrix4fv(loc, count, GL_FALSE, static_cast<const GLfloat *>(value));
    } else if (type == VECTOR4) {
        VernonOpenGLBackend.glUniform4fv(loc, count, static_cast<const GLfloat *>(value));
    } else if (type == VECTOR3) {
        VernonOpenGLBackend.glUniform3fv(loc, count, static_cast<const GLfloat *>(value));
    } else if (type == VECTOR2) {
        VernonOpenGLBackend.glUniform2fv(loc, count, static_cast<const GLfloat *>(value));
    } else if (type == SCALAR_FLOAT) {
        VernonOpenGLBackend.glUniform1fv(loc, count, static_cast<const GLfloat *>(value));
    } else if (type == SCALAR_INT) {
        VernonOpenGLBackend.glUniform1iv(loc, count, static_cast<const int *>(value));
    } else if (type == SAMPLER2D) {
        VernonOpenGLBackend.glUniform1iv(loc, count, static_cast<const int *>(value));
    }
}

void Shader::bindUniformBlock(const std::string &name) {
    unsigned int uniformBlockIndex = VernonOpenGLBackend.glGetUniformBlockIndex(shader.programId(), name.c_str());
    VernonOpenGLBackend.glUniformBlockBinding(shader.programId(), uniformBlockIndex, 0);
}

int Shader::allocateSamplerID() {
    int id = Utils::firstMissingNonNegative(sampler_id);
    sampler_id.insert(id);
    return id;
}

Shader::~Shader() { shaderDelete(); }

} // namespace Render
} // namespace Vernon
