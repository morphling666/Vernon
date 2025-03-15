#pragma once
#ifndef SHADER_WRAPPER_H
#define SHADER_WRAPPER_H

#include "common.h"

namespace vernon {

class ShaderWrapper {
public:
    ShaderWrapper(const std::string &vert, const std::string &frag);
    void bind() const;
    void unbind() const;

private:
    class ShaderWrapperImpl;
    std::shared_ptr<ShaderWrapperImpl> _impl;
};

std::unique_ptr<ShaderWrapper> new_shader(rust::Str vert, rust::Str frag);

} // namespace vernon
#endif