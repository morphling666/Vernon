#include "shader.h"
#include "env.h"
#include "logger/logger.h"
#include "utils/resource.h"
#include "utils/utils.h"

#include <fstream>
#include <string>

namespace vernon {
namespace render {

Shader::Shader(const Shader &shader) { *this = shader; }

Shader &Shader::operator=(const Shader &shader) {
    if (shader_program_id.has_value())
        utils::DeviceResource<Shader>::instance().decreaseRef(shader_program_id.value());
    shader_program_id = shader.shader_program_id;
    sampler_id = shader.sampler_id;
    if (shader_program_id.has_value())
        utils::DeviceResource<Shader>::instance().increaseRef(shader_program_id.value());
    return *this;
}

void Shader::shaderInit(const std::string &vert, const std::string &frag) {
#ifdef USE_QT_BACKEDN
    bool success = shader.addShaderFromSourceFile(QOpenGLShader::Vertex, QString(vert.c_str()));
    if (!success) {
        VLogging.getLogger("Shader").VError("Vertex Shader add failed!, {}", shader.log().toStdString());
        return;
    }

    success = shader.addShaderFromSourceFile(QOpenGLShader::Fragment, QString(frag.c_str()));
    if (!success) {
        VLogging.getLogger("Shader").VError("Fragment Shader add failed!, {}", shader.log().toStdString());
        return;
    }

    success = shader.link();
    if (!success) {
        VLogging.getLogger("Shader").VError("Shader link failed!, {}", shader.log().toStdString());
    }
#else
    if (shader_program_id.has_value()) {
        sampler_id.clear();
        utils::DeviceResource<Shader>::instance().decreaseRef(shader_program_id.value());
    }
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
        VLogging.getLogger("Shader").VError("SHADER::FILE_NOT_SUCCESSFULLY_READ: {}", e.what());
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
        VLogging.getLogger("Shader").VError("SHADER::VERTEX::COMPILATION_FAILED\n {}", infoLog);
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
        VLogging.getLogger("Shader").VError("SHADER::FRAGMENT::COMPILATION_FAILED\n {}", infoLog);
    }
    // checkCompileErrors(fragment, "FRAGMENT");
    // shader Program
    shader_program_id = VernonOpenGLBackend.glCreateProgram();
    VernonOpenGLBackend.glAttachShader(shader_program_id.value(), vertex);
    VernonOpenGLBackend.glAttachShader(shader_program_id.value(), fragment);
    VernonOpenGLBackend.glLinkProgram(shader_program_id.value());
    // check for linking errors
    VernonOpenGLBackend.glGetProgramiv(shader_program_id.value(), GL_LINK_STATUS, &success);
    if (!success) {
        VernonOpenGLBackend.glGetProgramInfoLog(shader_program_id.value(), 1024, NULL, infoLog);
        std::cout << "ERROR::SHADER::PROGRAM::LINKING_FAILED\n" << infoLog << std::endl;
    }
    // checkCompileErrors(ID, "PROGRAM");
    utils::DeviceResource<Shader>::instance().increaseRef(shader_program_id.value());
    // delete the shaders as they're linked into our program now and no longer necessary
    VernonOpenGLBackend.glDeleteShader(vertex);
    VernonOpenGLBackend.glDeleteShader(fragment);
#endif
}

GLuint Shader::getProgramID() {
#ifdef USE_QT_BACKEDN
    return shader.programId();
#else
    return shader_program_id.value();
#endif
}

void Shader::shaderBind() {
#ifdef USE_QT_BACKEDN
    shader.bind();
#else
    glUseProgram(shader_program_id.value());
#endif
}

void Shader::shaderRelease() {
    sampler_id.clear();
#ifdef USE_QT_BACKEDN
    shader.release();
#endif
}

void Shader::releaseResource(GLuint program_id) {
    std::cout << "release shader=" << program_id << std::endl;
    glDeleteProgram(program_id);
}

void Shader::shaderDelete() {
#ifdef USE_QT_BACKEDN
    shader.removeAllShaders();
#else
    if (shader_program_id.has_value())
        utils::DeviceResource<Shader>::instance().decreaseRef(shader_program_id.value());
#endif
}

void Shader::SetUniformLocation(const void *value, UniformType type, size_t count, const std::string &name) {
    GLuint loc = glGetUniformLocation(getProgramID(), name.c_str());
    switch (type) {
    case UniformType::Matrix2:
        glUniformMatrix2fv(loc, count, GL_FALSE, static_cast<const GLfloat *>(value));
        break;
    case UniformType::Matrix3:
        glUniformMatrix3fv(loc, count, GL_FALSE, static_cast<const GLfloat *>(value));
        break;
    case UniformType::Matrix4:
        glUniformMatrix4fv(loc, count, GL_FALSE, static_cast<const GLfloat *>(value));
        break;
    case UniformType::Vector2:
        glUniform2fv(loc, count, static_cast<const GLfloat *>(value));
        break;
    case UniformType::Vector3:
        glUniform3fv(loc, count, static_cast<const GLfloat *>(value));
        break;
    case UniformType::Vector4:
        glUniform4fv(loc, count, static_cast<const GLfloat *>(value));
        break;
    case UniformType::Float:
        glUniform1fv(loc, count, static_cast<const GLfloat *>(value));
        break;
    case UniformType::Int:
    case UniformType::Sampler2D:
    case UniformType::Sampler3D:
    case UniformType::SamplerBuffer:
        glUniform1iv(loc, count, static_cast<const int *>(value));
        break;
    default:
        VERNON_PANIC("Invalid UniformType");
        break;
    }
}

void Shader::bindUniformBlock(const std::string &name) {
    unsigned int uniformBlockIndex = glGetUniformBlockIndex(getProgramID(), name.c_str());
    glUniformBlockBinding(getProgramID(), uniformBlockIndex, 0);
}

int Shader::allocateSamplerID() {
    int id = utils::firstMissingNonNegative(sampler_id);
    sampler_id.insert(id);
    return id;
}

Shader::~Shader() { shaderDelete(); }

ShaderLibrary::ShaderLibrary() {
    Shader scene;
    scene.shaderInit(vernon_base_dir + "Vernon/shaders/scene.vert", vernon_base_dir + "Vernon/shaders/scene.frag");
    shaders_["Scene"] = scene;

    Shader default_vertex;
    default_vertex.shaderInit(vernon_base_dir + "Vernon/shaders/default_vertex.vert",
                              vernon_base_dir + "Vernon/shaders/default_vertex.frag");
    shaders_["DefaultVertex"] = default_vertex;

    Shader default_edge;
    default_edge.shaderInit(vernon_base_dir + "Vernon/shaders/default_edge.vert",
                            vernon_base_dir + "Vernon/shaders/default_edge.frag");
    shaders_["DefaultEdge"] = default_edge;

    Shader blinn_phong;
    blinn_phong.shaderInit(vernon_base_dir + "Vernon/shaders/blinnphong.vert",
                           vernon_base_dir + "Vernon/shaders/blinnphong.frag");
    shaders_["BlinnPhong"] = blinn_phong;
    Shader pbr;
    pbr.shaderInit(vernon_base_dir + "Vernon/shaders/pbr.vert", vernon_base_dir + "Vernon/shaders/pbr.frag");
    shaders_["PBR"] = pbr;
    Shader shadow_map;
    shadow_map.shaderInit(vernon_base_dir + "Vernon/shaders/shadow_map.vert",
                          vernon_base_dir + "Vernon/shaders/shadow_map.frag");
    shaders_["ShadowMap"] = shadow_map;
    Shader cubemap;
    cubemap.shaderInit(vernon_base_dir + "Vernon/shaders/cube_map.vert",
                       vernon_base_dir + "Vernon/shaders/cube_map.frag");
    shaders_["CubeMap"] = cubemap;
    Shader ssr;
    ssr.shaderInit(vernon_base_dir + "Vernon/shaders/ssr.vert", vernon_base_dir + "Vernon/shaders/ssr.frag");
    shaders_["SSR"] = ssr;

    Shader skin_blinn_phong;
    skin_blinn_phong.shaderInit(vernon_base_dir + "Vernon/shaders/skin_mesh.vert",
                                vernon_base_dir + "Vernon/shaders/blinnphong.frag");
    shaders_["SkinMeshBlinnPhong"] = skin_blinn_phong;

    Shader skin_pbr;
    skin_pbr.shaderInit(vernon_base_dir + "Vernon/shaders/skin_mesh.vert", vernon_base_dir + "Vernon/shaders/pbr.frag");
    shaders_["SkinMeshPBR"] = skin_pbr;

    registerFeature("EnableSkinMesh");
}

void ShaderLibrary::registerShader(const std::string &name, const Shader &shader) { shaders_[name] = shader; }

Shader &ShaderLibrary::getShaderByName(const std::string &name) { return shaders_[name]; }

} // namespace render
} // namespace vernon
