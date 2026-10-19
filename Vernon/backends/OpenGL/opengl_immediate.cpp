#include "opengl_immediate.h"

#include "backends/OpenGL/opengl_impl.h"
#include "backends/rhi_error.h"

#include <utility>

namespace vernon::backend::opengl {

namespace {

// glClearBufferfv on an integer color buffer is undefined, so the attachment's component type selects the entry point.
void clearColorAttachment(u32 location, const VernonClearColor &color) {
    GLint component_type = GL_FLOAT;
    glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0 + location,
                                          GL_FRAMEBUFFER_ATTACHMENT_COMPONENT_TYPE, &component_type);
    const GLint buffer = static_cast<GLint>(location);
    if (component_type == GL_UNSIGNED_INT) {
        glClearBufferuiv(GL_COLOR, buffer, color.u32);
    } else if (component_type == GL_INT) {
        glClearBufferiv(GL_COLOR, buffer, color.i32);
    } else {
        glClearBufferfv(GL_COLOR, buffer, color.f32);
    }
}

} // namespace

ImmediateTargets::~ImmediateTargets() {
    while (!active_rendering_.empty()) {
        (void)end();
    }
}

ImmediateTargets::ActiveRendering &ImmediateTargets::pushRendering(u32 width, u32 height) {
    ActiveRendering &active = active_rendering_.emplace_back();
    active.width = width;
    active.height = height;
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &active.previous_framebuffer);
    glGetIntegerv(GL_VIEWPORT, active.previous_viewport.data());
    glGetIntegerv(GL_SCISSOR_BOX, active.previous_scissor.data());
    active.previous_scissor_enabled = static_cast<u8>(glIsEnabled(GL_SCISSOR_TEST) ? 1 : 0);
    return active;
}

void ImmediateTargets::resetTargetState(u32 width, u32 height) {
    // Clears are masked by color/depth masks and GL_SCISSOR_TEST. Reset them
    // before LoadClear so begin matches the old Framebuffer bind + glClear path
    // (which ran with full-frame scissor and writable masks).
    glDisable(GL_SCISSOR_TEST);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDepthMask(GL_TRUE);
    glViewport(0, 0, static_cast<GLsizei>(width), static_cast<GLsizei>(height));
    glScissor(0, 0, static_cast<GLsizei>(width), static_cast<GLsizei>(height));
}

Result<Unit, std::string> ImmediateTargets::begin(const ImmediateRenderingDescriptor &descriptor) {
    if (descriptor.width == 0 || descriptor.height == 0 ||
        (descriptor.color_attachment_count != 0 && descriptor.color_attachments == nullptr) ||
        (descriptor.color_attachment_count == 0 && descriptor.depth_stencil_attachment == nullptr)) {
        return Err("Invalid immediate rendering scope");
    }
    ActiveRendering &active = pushRendering(descriptor.width, descriptor.height);
    glGenFramebuffers(1, &active.framebuffer);
    glBindFramebuffer(GL_FRAMEBUFFER, active.framebuffer);
    std::vector<GLenum> draw_buffers;
    draw_buffers.reserve(descriptor.color_attachment_count);
    for (usize index = 0; index < descriptor.color_attachment_count; ++index) {
        const VernonRhiColorAttachment &attachment = descriptor.color_attachments[index];
        u64 native_view = 0;
        if (vernonRhiDeviceGetImageViewNativeHandle(device_, attachment.view, &native_view) != VERNON_RHI_STATUS_OK) {
            (void)end();
            return Err(rhiLastError(device_, "Failed to resolve a color target image view"));
        }
        const GLenum native_attachment = GL_COLOR_ATTACHMENT0 + attachment.location;
        glFramebufferTexture(GL_FRAMEBUFFER, native_attachment, static_cast<GLuint>(native_view), 0);
        draw_buffers.push_back(native_attachment);
        if (attachment.store_operation == VERNON_RHI_STORE_DISCARD) {
            active.discard_attachments.push_back(native_attachment);
        }
    }
    if (draw_buffers.empty()) {
        glDrawBuffer(GL_NONE);
        glReadBuffer(GL_NONE);
    } else {
        glDrawBuffers(static_cast<GLsizei>(draw_buffers.size()), draw_buffers.data());
    }
    if (descriptor.depth_stencil_attachment != nullptr) {
        const VernonRhiDepthStencilAttachment &attachment = *descriptor.depth_stencil_attachment;
        u64 native_view = 0;
        if (vernonRhiDeviceGetImageViewNativeHandle(device_, attachment.view, &native_view) != VERNON_RHI_STATUS_OK) {
            (void)end();
            return Err(rhiLastError(device_, "Failed to resolve a depth target image view"));
        }
        const bool has_stencil = (descriptor.depth_stencil_aspects & VERNON_RHI_IMAGE_ASPECT_STENCIL) != 0;
        const GLenum native_attachment = has_stencil ? GL_DEPTH_STENCIL_ATTACHMENT : GL_DEPTH_ATTACHMENT;
        glFramebufferTexture(GL_FRAMEBUFFER, native_attachment, static_cast<GLuint>(native_view), 0);
        if (attachment.depth_store_operation == VERNON_RHI_STORE_DISCARD) {
            active.discard_attachments.push_back(GL_DEPTH_ATTACHMENT);
        }
        if (has_stencil && attachment.stencil_store_operation == VERNON_RHI_STORE_DISCARD) {
            active.discard_attachments.push_back(GL_STENCIL_ATTACHMENT);
        }
    }
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        (void)end();
        return Err("OpenGL failed to materialize the render target");
    }
    resetTargetState(descriptor.width, descriptor.height);
    for (usize index = 0; index < descriptor.color_attachment_count; ++index) {
        const VernonRhiColorAttachment &attachment = descriptor.color_attachments[index];
        if (attachment.load_operation == VERNON_RHI_LOAD_CLEAR) {
            clearColorAttachment(attachment.location, attachment.clear_color);
        }
    }
    if (descriptor.depth_stencil_attachment != nullptr) {
        const VernonRhiDepthStencilAttachment &attachment = *descriptor.depth_stencil_attachment;
        if (attachment.depth_load_operation == VERNON_RHI_LOAD_CLEAR) {
            glClearBufferfv(GL_DEPTH, 0, &attachment.clear_depth);
        }
        if ((descriptor.depth_stencil_aspects & VERNON_RHI_IMAGE_ASPECT_STENCIL) != 0 &&
            attachment.stencil_load_operation == VERNON_RHI_LOAD_CLEAR) {
            const GLint clear_stencil = static_cast<GLint>(attachment.clear_stencil);
            glClearBufferiv(GL_STENCIL, 0, &clear_stencil);
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> ImmediateTargets::end() {
    if (active_rendering_.empty()) {
        return Err("No immediate rendering scope is active");
    }
    ActiveRendering &active = active_rendering_.back();
    if (!active.discard_attachments.empty()) {
        glInvalidateFramebuffer(GL_FRAMEBUFFER, static_cast<GLsizei>(active.discard_attachments.size()),
                                active.discard_attachments.data());
    }
    glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(active.previous_framebuffer));
    glViewport(active.previous_viewport[0], active.previous_viewport[1], active.previous_viewport[2],
               active.previous_viewport[3]);
    glScissor(active.previous_scissor[0], active.previous_scissor[1], active.previous_scissor[2],
              active.previous_scissor[3]);
    if (active.previous_scissor_enabled != 0) {
        glEnable(GL_SCISSOR_TEST);
    } else {
        glDisable(GL_SCISSOR_TEST);
    }
    glDeleteFramebuffers(1, &active.framebuffer);
    active_rendering_.pop_back();
    return Ok(unit);
}

Result<Unit, std::string> ImmediateTargets::resume() {
    if (active_rendering_.empty()) {
        return Err("No immediate rendering scope is active");
    }
    const ActiveRendering &active = active_rendering_.back();
    glBindFramebuffer(GL_FRAMEBUFFER, active.framebuffer);
    glViewport(0, 0, static_cast<GLsizei>(active.width), static_cast<GLsizei>(active.height));
    glDisable(GL_SCISSOR_TEST);
    glScissor(0, 0, static_cast<GLsizei>(active.width), static_cast<GLsizei>(active.height));
    return Ok(unit);
}

Result<Unit, std::string> ImmediateTargets::establishDrawState() {
    // The non-indexed blend, color mask and enable calls also reset the per-attachment state that Runtime sets on
    // every draw buffer of a multiple-target pass.
    glDisable(GL_SCISSOR_TEST);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glBlendEquation(GL_FUNC_ADD);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDisable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);
    glDisable(GL_POLYGON_OFFSET_FILL);
    glDisable(GL_STENCIL_TEST);
    glStencilMask(0xFFFFFFFFU);
    // Unbinding keeps Engine attribute setup from editing the vertex array and program the last Runtime draw bound.
    glUseProgram(0);
    glBindVertexArray(0);
    // A bound sampler object overrides the sampling state of every texture on its unit, which Engine passes set.
    GLint units = 0;
    glGetIntegerv(GL_MAX_COMBINED_TEXTURE_IMAGE_UNITS, &units);
    for (GLint index = 0; index < units; ++index) {
        glBindSampler(static_cast<GLuint>(index), 0);
    }
    return Ok(unit);
}

Result<Unit, std::string> ImmediateTargets::copyDepth(VernonRhiImageView source, VernonRhiImageView destination,
                                                      u32 width, u32 height) {
    u64 source_native = 0;
    u64 destination_native = 0;
    if (vernonRhiDeviceGetImageViewNativeHandle(device_, source, &source_native) != VERNON_RHI_STATUS_OK ||
        vernonRhiDeviceGetImageViewNativeHandle(device_, destination, &destination_native) != VERNON_RHI_STATUS_OK) {
        return Err(rhiLastError(device_, "Failed to resolve a depth copy image view"));
    }
    GLint previous_read = 0;
    GLint previous_draw = 0;
    glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &previous_read);
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &previous_draw);
    GLuint framebuffers[2]{};
    glGenFramebuffers(2, framebuffers);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, framebuffers[0]);
    glFramebufferTexture(GL_READ_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, static_cast<GLuint>(source_native), 0);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, framebuffers[1]);
    glFramebufferTexture(GL_DRAW_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, static_cast<GLuint>(destination_native), 0);
    glBlitFramebuffer(0, 0, static_cast<GLint>(width), static_cast<GLint>(height), 0, 0, static_cast<GLint>(width),
                      static_cast<GLint>(height), GL_DEPTH_BUFFER_BIT, GL_NEAREST);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(previous_read));
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(previous_draw));
    glDeleteFramebuffers(2, framebuffers);
    return Ok(unit);
}

} // namespace vernon::backend::opengl
