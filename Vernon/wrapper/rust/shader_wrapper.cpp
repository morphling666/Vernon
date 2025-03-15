#include "shader_wrapper.h"
#include "render/shader.h"

namespace vernon {

class ShaderWrapper::ShaderWrapperImpl {
public:
    ShaderWrapperImpl(const std::string &vert, const std::string &frag) { shader.shaderInit(vert, frag); }
    render::Shader shader;
};

ShaderWrapper::ShaderWrapper(const std::string &vert, const std::string &frag)
    : _impl(std::make_shared<ShaderWrapper::ShaderWrapperImpl>(vert, frag)) {}

void ShaderWrapper::bind() const { _impl->shader.shaderBind(); }

void ShaderWrapper::unbind() const { _impl->shader.shaderRelease(); }

std::unique_ptr<ShaderWrapper> new_shader(rust::Str vert, rust::Str frag) {
    return std::make_unique<ShaderWrapper>(rustStr2stdString(vert), rustStr2stdString(frag));
}

} // namespace vernon