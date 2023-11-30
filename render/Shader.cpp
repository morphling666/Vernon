#include "Shader.h"
#include "logger/logger.h"
#include "utils/utils.h"

#include <string>

namespace Vernon {
namespace Render {

void Shader::shaderInit(const std::string &vert, const std::string &frag) {
#ifdef USE_QT_BACKEDN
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
#else
    std::string vertexCode;
    std::string fragmentCode;
    std::ifstream vShaderFile;
    std::ifstream fShaderFile;
    // ensure ifstream objects can throw exceptions:
    vShaderFile.exceptions(std::ifstream::failbit | std::ifstream::badbit);
    fShaderFile.exceptions(std::ifstream::failbit | std::ifstream::badbit);
    try {
        // open files
        vShaderFile.open(vert);
        fShaderFile.open(frag);
        std::stringstream vShaderStream, fShaderStream;
        // read file's buffer contents into streams
        vShaderStream << vShaderFile.rdbuf();
        fShaderStream << fShaderFile.rdbuf();
        // close file handlers
        vShaderFile.close();
        fShaderFile.close();
        // convert stream into string
        vertexCode = vShaderStream.str();
        fragmentCode = fShaderStream.str();
    } catch (std::ifstream::failure &e) {
        VernonLogging.getLogger("Shader").VError("SHADER::FILE_NOT_SUCCESSFULLY_READ: {}", e.what());
    }
    const char *vShaderCode = vertexCode.c_str();
    const char *fShaderCode = fragmentCode.c_str();
    // 2. compile shaders
    unsigned int vertex, fragment;
    // vertex shader
    vertex = VernonOpenGLBackend.glCreateShader(GL_VERTEX_SHADER);
    VernonOpenGLBackend.glShaderSource(vertex, 1, &vShaderCode, NULL);
    VernonOpenGLBackend.glCompileShader(vertex);
    int success;
    char infoLog[1024];
    VernonOpenGLBackend.glGetShaderiv(vertex, GL_COMPILE_STATUS, &success);
    if (!success) {
        VernonOpenGLBackend.glGetShaderInfoLog(vertex, 1024, NULL, infoLog);
        VernonLogging.getLogger("Shader").VError("SHADER::VERTEX::COMPILATION_FAILED\n {}", infoLog);
    }
    // checkCompileErrors(vertex, "VERTEX");
    // fragment Shader
    fragment = VernonOpenGLBackend.glCreateShader(GL_FRAGMENT_SHADER);
    VernonOpenGLBackend.glShaderSource(fragment, 1, &fShaderCode, NULL);
    VernonOpenGLBackend.glCompileShader(fragment);
    // check for shader compile errors
    VernonOpenGLBackend.glGetShaderiv(fragment, GL_COMPILE_STATUS, &success);
    if (!success) {
        VernonOpenGLBackend.glGetShaderInfoLog(fragment, 1024, NULL, infoLog);
        VernonLogging.getLogger("Shader").VError("SHADER::FRAGMENT::COMPILATION_FAILED\n {}", infoLog);
    }
    // checkCompileErrors(fragment, "FRAGMENT");
    // shader Program
    shader_program_id = VernonOpenGLBackend.glCreateProgram();
    VernonOpenGLBackend.glAttachShader(shader_program_id, vertex);
    VernonOpenGLBackend.glAttachShader(shader_program_id, fragment);
    VernonOpenGLBackend.glLinkProgram(shader_program_id);
    // check for linking errors
    VernonOpenGLBackend.glGetProgramiv(shader_program_id, GL_LINK_STATUS, &success);
    if (!success) {
        VernonOpenGLBackend.glGetProgramInfoLog(shader_program_id, 1024, NULL, infoLog);
        std::cout << "ERROR::SHADER::PROGRAM::LINKING_FAILED\n" << infoLog << std::endl;
    }
    // checkCompileErrors(ID, "PROGRAM");
    // delete the shaders as they're linked into our program now and no longer necessary
    VernonOpenGLBackend.glDeleteShader(vertex);
    VernonOpenGLBackend.glDeleteShader(fragment);
#endif
}

GLuint Shader::getProgramID() {
#ifdef USE_QT_BACKEDN
    return shader.programId();
#else
    return shader_program_id;
#endif
}

void Shader::shaderBind() {
#ifdef USE_QT_BACKEDN
    shader.bind();
#else
    glUseProgram(shader_program_id);
#endif
}

void Shader::shaderRelease() {
    sampler_id.clear();
#ifdef USE_QT_BACKEDN
    shader.release();
#endif
}

void Shader::shaderDelete() {
#ifdef USE_QT_BACKEDN
    shader.removeAllShaders();
#else
    glDeleteProgram(shader_program_id);
#endif
}

void Shader::SetUniformLocation(void *value, UniformType type, size_t count, const std::string &name) {
    GLuint loc = VernonOpenGLBackend.glGetUniformLocation(getProgramID(), name.c_str());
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
    unsigned int uniformBlockIndex = VernonOpenGLBackend.glGetUniformBlockIndex(getProgramID(), name.c_str());
    VernonOpenGLBackend.glUniformBlockBinding(getProgramID(), uniformBlockIndex, 0);
}

int Shader::allocateSamplerID() {
    int id = Utils::firstMissingNonNegative(sampler_id);
    sampler_id.insert(id);
    return id;
}

Shader::~Shader() { shaderDelete(); }

} // namespace Render
} // namespace Vernon
