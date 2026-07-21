#include "shader.h"
#include "env.h"
#include "logger/logger.h"
#include "utils/resource.h"
#include "utils/utils.h"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <string>

namespace vernon {
namespace render {
namespace {

Result<std::string, std::string> readShaderSource(const std::string &path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return Err("Cannot open shader source: " + path);
    }
    std::string source((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    if (input.bad()) {
        return Err("Cannot read shader source: " + path);
    }
    return Ok(std::move(source));
}

std::string shaderCompileLog(GLuint shader) {
    GLint size = 0;
    glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &size);
    std::string log(static_cast<usize>(std::max(size, 1)), '\0');
    GLsizei written = 0;
    glGetShaderInfoLog(shader, size, &written, log.data());
    log.resize(static_cast<usize>(std::max(written, 0)));
    return log;
}

Result<GLuint, std::string> compileShader(GLenum stage, const std::string &source, const char *stage_name) {
    const GLuint shader = glCreateShader(stage);
    const char *source_data = source.c_str();
    glShaderSource(shader, 1, &source_data, nullptr);
    glCompileShader(shader);
    GLint success = GL_FALSE;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
    if (success == GL_TRUE) {
        return Ok(shader);
    }
    std::string error = std::string(stage_name) + " shader compilation failed: " + shaderCompileLog(shader);
    glDeleteShader(shader);
    return Err(std::move(error));
}

} // namespace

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
    auto vertex_source = readShaderSource(vert);
    if (!vertex_source) {
        VLogging.getLogger("Shader").VError("{}", vertex_source.unwrap_err());
        return;
    }
    auto fragment_source = readShaderSource(frag);
    if (!fragment_source) {
        VLogging.getLogger("Shader").VError("{}", fragment_source.unwrap_err());
        return;
    }
    auto initialized = shaderInitSource(vertex_source.unwrap(), fragment_source.unwrap());
    if (!initialized) {
        VLogging.getLogger("Shader").VError("{}", initialized.unwrap_err());
    }
}

Result<Unit, std::string> Shader::shaderInitSource(const std::string &vertex_source,
                                                   const std::string &fragment_source) {
    auto vertex = compileShader(GL_VERTEX_SHADER, vertex_source, "Vertex");
    if (!vertex) {
        return Err(std::move(vertex).unwrap_err());
    }
    auto fragment = compileShader(GL_FRAGMENT_SHADER, fragment_source, "Fragment");
    if (!fragment) {
        glDeleteShader(vertex.unwrap());
        return Err(std::move(fragment).unwrap_err());
    }

    const GLuint program = glCreateProgram();
    glAttachShader(program, vertex.unwrap());
    glAttachShader(program, fragment.unwrap());
    glLinkProgram(program);
    GLint success = GL_FALSE;
    glGetProgramiv(program, GL_LINK_STATUS, &success);
    glDeleteShader(vertex.unwrap());
    glDeleteShader(fragment.unwrap());
    if (success != GL_TRUE) {
        GLint size = 0;
        glGetProgramiv(program, GL_INFO_LOG_LENGTH, &size);
        std::string log(static_cast<usize>(std::max(size, 1)), '\0');
        GLsizei written = 0;
        glGetProgramInfoLog(program, size, &written, log.data());
        log.resize(static_cast<usize>(std::max(written, 0)));
        glDeleteProgram(program);
        return Err("Shader link failed: " + log);
    }

    if (shader_program_id.has_value()) {
        utils::DeviceResource<Shader>::instance().decreaseRef(shader_program_id.value());
    }
    sampler_id.clear();
    shader_program_id = program;
    utils::DeviceResource<Shader>::instance().increaseRef(program);
    return Ok(unit);
}

GLuint Shader::getProgramID() { return shader_program_id.value(); }

void Shader::shaderBind() { glUseProgram(shader_program_id.value()); }

void Shader::shaderRelease() { sampler_id.clear(); }

void Shader::releaseResource(GLuint program_id) {
    std::cout << "release shader=" << program_id << std::endl;
    glDeleteProgram(program_id);
}

void Shader::shaderDelete() {
    if (shader_program_id.has_value())
        utils::DeviceResource<Shader>::instance().decreaseRef(shader_program_id.value());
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

Result<Unit, std::string> ShaderLibrary::registerShaderSource(const std::string &name, const std::string &vertex_source,
                                                              const std::string &fragment_source) {
    if (name.empty()) {
        return Err("Shader name must not be empty");
    }
    Shader shader;
    auto initialized = shader.shaderInitSource(vertex_source, fragment_source);
    if (!initialized) {
        return Err(std::move(initialized).unwrap_err());
    }
    registerShader(name, shader);
    return Ok(unit);
}

Shader &ShaderLibrary::getShaderByName(const std::string &name) { return shaders_[name]; }

} // namespace render
} // namespace vernon
