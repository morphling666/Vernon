#ifndef VERNON_OPENGL_IMPL_H
#define VERNON_OPENGL_IMPL_H

// #define USE_QT_BACKEDN
#ifdef USE_QT_BACKEDN

#include <QOpenGLFunctions>
#if defined(VERNON_OPENGL_ES3)
#include <QOpenGLExtraFunctions>
#else
#include <QOpenGLFunctions_3_3_Core>
#endif
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLVersionFunctionsFactory>
#include <QOpenGLWidget>
#else
#define GL_SILENCE_DEPRECATION
#if defined(IMGUI_IMPL_OPENGL_ES2)
#include <GLES2/gl2.h>
#endif

#if defined(WIN32)
#include <GL/glew.h>
#endif
#if defined(__linux__)
#include <glad/gl.h>
#endif
#define GLFW_INCLUDE_GLCOREARB
#include <GLFW/glfw3.h> // Will drag system OpenGL headers
#endif
#include <optional>
#include <unordered_map>
namespace vernon {

#ifdef USE_QT_BACKEDN
#if defined(VERNON_OPENGL_ES3)
typedef QOpenGLExtraFunctions VernonOpenGLFunction;
#else
typedef QOpenGLFunctions_3_3_Core OpenGLFunction;
#endif

typedef QOpenGLContext OpenGLContext;
typedef QOpenGLShaderProgram OpenGLShaderProgram;
typedef QOpenGLWidget VisualWindow;

#else
// class MainWindow;
// typedef MainWindow VisualWindow;
class OpenGLFunction {
public:
    OpenGLFunction() {}
    inline void glGenBuffers(GLsizei n, GLuint *buffers) { return ::glGenBuffers(n, buffers); }
    inline void glBufferData(GLenum target, GLsizeiptr size, void *data, GLenum usage) {
        return ::glBufferData(target, size, data, usage);
    }
    inline void glBindBuffer(GLenum target, GLuint buffer) { return ::glBindBuffer(target, buffer); }
    inline void glDeleteBuffers(GLsizei n, const GLuint *buffers) { return ::glDeleteBuffers(n, buffers); }
    inline void glGenVertexArrays(GLsizei n, GLuint *arrays) { return ::glGenVertexArrays(n, arrays); }
    inline void glBindVertexArray(GLuint array) { return ::glBindVertexArray(array); }
    inline void glVertexAttribPointer(GLuint index, GLint size, GLenum type, GLboolean normalized, GLsizei stride,
                                      const GLvoid *pointer) {
        return ::glVertexAttribPointer(index, size, type, normalized, stride, pointer);
    }
    inline void glEnableVertexAttribArray(GLuint index) { return ::glEnableVertexAttribArray(index); }
    inline void glDeleteVertexArrays(GLsizei n, const GLuint *arrays) { return ::glDeleteVertexArrays(n, arrays); }
    inline void glDrawBuffers(GLsizei n, const GLenum *bufs) { return ::glDrawBuffers(n, bufs); }
    inline void glDrawArrays(GLenum mode, GLint first, GLsizei count) { return ::glDrawArrays(mode, first, count); }
    inline void glDrawElements(GLenum mode, GLsizei count, GLenum type, const GLvoid *indices) {
        return ::glDrawElements(mode, count, type, indices);
    }
    inline void glGenFramebuffers(GLsizei n, GLuint *framebuffers) { return ::glGenFramebuffers(n, framebuffers); }
    inline void glBindFramebuffer(GLenum target, GLuint framebuffer) {
        return ::glBindFramebuffer(target, framebuffer);
    }
    inline void glFramebufferTexture(GLenum target, GLenum attachment, GLuint texture, GLint level) {
        return ::glFramebufferTexture(target, attachment, texture, level);
    }
    inline GLenum glCheckFramebufferStatus(GLenum target) { return ::glCheckFramebufferStatus(target); }
    inline void glDeleteFramebuffers(GLsizei n, const GLuint *framebuffers) {
        return ::glDeleteFramebuffers(n, framebuffers);
    }
    inline void glGenRenderbuffers(GLsizei n, GLuint *renderbuffers) { return ::glGenRenderbuffers(n, renderbuffers); }
    inline void glBindRenderbuffer(GLenum target, GLuint renderbuffer) {
        return ::glBindRenderbuffer(target, renderbuffer);
    }
    inline void glRenderbufferStorage(GLenum target, GLenum internalformat, GLsizei width, GLsizei height) {
        return ::glRenderbufferStorage(target, internalformat, width, height);
    }
    inline void glFramebufferRenderbuffer(GLenum target, GLenum attachment, GLenum renderbuffertarget,
                                          GLuint renderbuffer) {
        return ::glFramebufferRenderbuffer(target, attachment, renderbuffertarget, renderbuffer);
    }
    inline void glDeleteRenderbuffers(GLsizei n, const GLuint *renderbuffers) {
        return ::glDeleteRenderbuffers(n, renderbuffers);
    }
    inline void glGenerateMipmap(GLenum target) { return ::glGenerateMipmap(target); }
    inline void glGenTextures(GLsizei n, GLuint *textures) { return ::glGenTextures(n, textures); }
    inline void glDeleteTextures(GLsizei n, const GLuint *textures) { return ::glDeleteTextures(n, textures); }
    inline void glActiveTexture(GLenum texture) { return ::glActiveTexture(texture); }
    inline void glBindTexture(GLenum target, GLuint texture) { return ::glBindTexture(target, texture); }
    inline void glTexImage1D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLint border,
                             GLenum format, GLenum type, const GLvoid *pixels) {
#if defined(VERNON_OPENGL_ES3)
        return ::glTexImage2D(target, level, internalformat, width, 1, border, format, type, pixels);
#else
        return ::glTexImage1D(target, level, internalformat, width, border, format, type, pixels);
#endif
    }
    inline void glTexImage2D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height,
                             GLint border, GLenum format, GLenum type, const GLvoid *pixels) {
        return ::glTexImage2D(target, level, internalformat, width, height, border, format, type, pixels);
    }
    inline void glTexImage3D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height,
                             GLsizei depth, GLint border, GLenum format, GLenum type, const GLvoid *pixels) {
        return ::glTexImage3D(target, level, internalformat, width, height, depth, border, format, type, pixels);
    }
    inline void glTexParameteri(GLenum target, GLenum pname, GLint param) {
        return ::glTexParameteri(target, pname, param);
    }
    inline void glViewport(GLint x, GLint y, GLsizei width, GLsizei height) {
        return ::glViewport(x, y, width, height);
    }
    inline GLint glGetUniformLocation(GLuint program, const GLchar *name) {
        return ::glGetUniformLocation(program, name);
    }
    inline void glUniformMatrix4fv(GLint location, GLsizei count, GLboolean transpose, const GLfloat *value) {
        return ::glUniformMatrix4fv(location, count, transpose, value);
    }
    inline GLuint glGetUniformBlockIndex(GLuint program, const GLchar *uniformBlockName) {
        return ::glGetUniformBlockIndex(program, uniformBlockName);
    }
    inline void glUniformBlockBinding(GLuint program, GLuint uniformBlockIndex, GLuint uniformBlockBinding) {
        return ::glUniformBlockBinding(program, uniformBlockIndex, uniformBlockBinding);
    }
    inline void glUniform4fv(GLint location, GLsizei count, const GLfloat *value) {
        return ::glUniform4fv(location, count, value);
    }
    inline void glUniform3fv(GLint location, GLsizei count, const GLfloat *value) {
        return ::glUniform3fv(location, count, value);
    }
    inline void glUniform2fv(GLint location, GLsizei count, const GLfloat *value) {
        return ::glUniform2fv(location, count, value);
    }
    inline void glUniform1fv(GLint location, GLsizei count, const GLfloat *value) {
        return ::glUniform1fv(location, count, value);
    }
    inline void glUniform1iv(GLint location, GLsizei count, const GLint *value) {
        return ::glUniform1iv(location, count, value);
    }
    inline void glBlendFunc(GLenum sfactor, GLenum dfactor) { return ::glBlendFunc(sfactor, dfactor); }
    inline void glDepthFunc(GLenum func) { return ::glDepthFunc(func); }
    inline void glClearColor(GLfloat red, GLfloat green, GLfloat blue, GLfloat alpha) {
        return ::glClearColor(red, green, blue, alpha);
    }
    inline void glClear(GLbitfield mask) { return ::glClear(mask); }
    inline void glEnable(GLenum cap) { return ::glEnable(cap); }
    inline GLuint glCreateShader(GLenum type) { return ::glCreateShader(type); }
    inline void glShaderSource(GLuint shader, GLsizei count, const GLchar *const *string, const GLint *length) {
        return ::glShaderSource(shader, count, string, length);
    }
    inline void glCompileShader(GLuint shader) { return ::glCompileShader(shader); }
    inline void glGetShaderiv(GLuint shader, GLenum pname, GLint *params) {
        return ::glGetShaderiv(shader, pname, params);
    }
    inline void glGetShaderInfoLog(GLuint shader, GLsizei bufSize, GLsizei *length, GLchar *infoLog) {
        return ::glGetShaderInfoLog(shader, bufSize, length, infoLog);
    }
    inline GLuint glCreateProgram() { return ::glCreateProgram(); }
    inline void glAttachShader(GLuint program, GLuint shader) { return ::glAttachShader(program, shader); }
    inline void glLinkProgram(GLuint program) { return ::glLinkProgram(program); }
    // check for linking errors
    inline void glGetProgramiv(GLuint program, GLenum pname, GLint *param) {
        return ::glGetProgramiv(program, pname, param);
    }
    inline void glGetProgramInfoLog(GLuint program, GLsizei bufSize, GLsizei *length, GLchar *infoLog) {
        return ::glGetProgramInfoLog(program, bufSize, length, infoLog);
    }
    inline void glDeleteShader(GLuint shader) { return ::glDeleteShader(shader); }
};

class OpenGLContext;

static OpenGLContext *context = nullptr;

class OpenGLContext {
public:
    OpenGLContext() {}
    static OpenGLContext *currentContext() { return context; }
    static void makeContextCurrent(OpenGLContext *ctx) { context = ctx; }
    OpenGLFunction *glFunction() { return &func; }

protected:
    OpenGLFunction func;
};

#endif

struct OpenGLVersionInfo {
    int gl_version;
    int glsl_version;
    int major;
    int minor;
};

class OpenGLBackend {
public:
    static std::optional<OpenGLVersionInfo> getOpenGLVersionInfo() {
        std::unordered_map<int, int> glsl_version_map = {
            {200, 110}, {210, 120}, {300, 130}, {310, 140}, {320, 150} // From 330 gl version is equal to glsl version
        };
        GLint major = 0;
        GLint minor = 0;
        glGetIntegerv(GL_MAJOR_VERSION, &major);
        glGetIntegerv(GL_MINOR_VERSION, &minor);

        int gl_version = major * 100 + minor * 10;
        int glsl_version = gl_version;
        if (glsl_version_map.count(gl_version)) {
            glsl_version = glsl_version_map[gl_version];
        } else if (gl_version < 330) {
            // did not match any version, error occur
            return std::nullopt;
        }
        return OpenGLVersionInfo{gl_version, glsl_version, major, minor};
    }
    static OpenGLBackend &instance() {
        static OpenGLBackend backend;
        return backend;
    }
    inline void glGenBuffers(GLsizei n, GLuint *buffers) { return gl_func->glGenBuffers(n, buffers); }
    inline void glBufferData(GLenum target, GLsizeiptr size, void *data, GLenum usage) {
        return gl_func->glBufferData(target, size, data, usage);
    }
    inline void glBindBuffer(GLenum target, GLuint buffer) { return gl_func->glBindBuffer(target, buffer); }
    inline void glDeleteBuffers(GLsizei n, const GLuint *buffers) { return gl_func->glDeleteBuffers(n, buffers); }
    inline void glGenVertexArrays(GLsizei n, GLuint *arrays) { return gl_func->glGenVertexArrays(n, arrays); }
    inline void glBindVertexArray(GLuint array) { return gl_func->glBindVertexArray(array); }
    inline void glVertexAttribPointer(GLuint index, GLint size, GLenum type, GLboolean normalized, GLsizei stride,
                                      const GLvoid *pointer) {
        return gl_func->glVertexAttribPointer(index, size, type, normalized, stride, pointer);
    }
    inline void glEnableVertexAttribArray(GLuint index) { return gl_func->glEnableVertexAttribArray(index); }
    inline void glDeleteVertexArrays(GLsizei n, const GLuint *arrays) {
        return gl_func->glDeleteVertexArrays(n, arrays);
    }
    inline void glDrawBuffers(GLsizei n, const GLenum *bufs) { return gl_func->glDrawBuffers(n, bufs); }
    inline void glDrawArrays(GLenum mode, GLint first, GLsizei count) {
        return gl_func->glDrawArrays(mode, first, count);
    }
    inline void glDrawElements(GLenum mode, GLsizei count, GLenum type, const GLvoid *indices) {
        return gl_func->glDrawElements(mode, count, type, indices);
    }
    inline void glGenFramebuffers(GLsizei n, GLuint *framebuffers) {
        return gl_func->glGenFramebuffers(n, framebuffers);
    }
    inline void glBindFramebuffer(GLenum target, GLuint framebuffer) {
        return gl_func->glBindFramebuffer(target, framebuffer);
    }
    inline void glFramebufferTexture(GLenum target, GLenum attachment, GLuint texture, GLint level) {
        return gl_func->glFramebufferTexture(target, attachment, texture, level);
    }
    inline GLenum glCheckFramebufferStatus(GLenum target) { return gl_func->glCheckFramebufferStatus(target); }
    inline void glDeleteFramebuffers(GLsizei n, const GLuint *framebuffers) {
        return gl_func->glDeleteFramebuffers(n, framebuffers);
    }
    inline void glGenRenderbuffers(GLsizei n, GLuint *renderbuffers) {
        return gl_func->glGenRenderbuffers(n, renderbuffers);
    }
    inline void glBindRenderbuffer(GLenum target, GLuint renderbuffer) {
        return gl_func->glBindRenderbuffer(target, renderbuffer);
    }
    inline void glRenderbufferStorage(GLenum target, GLenum internalformat, GLsizei width, GLsizei height) {
        return gl_func->glRenderbufferStorage(target, internalformat, width, height);
    }
    inline void glFramebufferRenderbuffer(GLenum target, GLenum attachment, GLenum renderbuffertarget,
                                          GLuint renderbuffer) {
        return gl_func->glFramebufferRenderbuffer(target, attachment, renderbuffertarget, renderbuffer);
    }
    inline void glDeleteRenderbuffers(GLsizei n, const GLuint *renderbuffers) {
        return gl_func->glDeleteRenderbuffers(n, renderbuffers);
    }
    inline void glGenerateMipmap(GLenum target) { return gl_func->glGenerateMipmap(target); }
    void glGenTextures(GLsizei n, GLuint *textures) { return gl_func->glGenTextures(n, textures); }
    inline void glDeleteTextures(GLsizei n, const GLuint *textures) { return gl_func->glDeleteTextures(n, textures); }
    inline void glActiveTexture(GLenum texture) { return gl_func->glActiveTexture(texture); }
    inline void glBindTexture(GLenum target, GLuint texture) { return gl_func->glBindTexture(target, texture); }
    inline void glTexImage1D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLint border,
                             GLenum format, GLenum type, const GLvoid *pixels) {
#if defined(VERNON_OPENGL_ES3)
        return gl_func->glTexImage2D(target, level, internalformat, width, 1, border, format, type, pixels);
#else
        return gl_func->glTexImage1D(target, level, internalformat, width, border, format, type, pixels);
#endif
    }
    inline void glTexImage2D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height,
                             GLint border, GLenum format, GLenum type, const GLvoid *pixels) {
        return gl_func->glTexImage2D(target, level, internalformat, width, height, border, format, type, pixels);
    }
    inline void glTexImage3D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height,
                             GLsizei depth, GLint border, GLenum format, GLenum type, const GLvoid *pixels) {
        return gl_func->glTexImage3D(target, level, internalformat, width, height, depth, border, format, type, pixels);
    }
    inline void glTexParameteri(GLenum target, GLenum pname, GLint param) {
        return gl_func->glTexParameteri(target, pname, param);
    }
    inline void glViewport(GLint x, GLint y, GLsizei width, GLsizei height) {
        return gl_func->glViewport(x, y, width, height);
    }
    inline GLint glGetUniformLocation(GLuint program, const GLchar *name) {
        return gl_func->glGetUniformLocation(program, name);
    }
    inline void glUniformMatrix4fv(GLint location, GLsizei count, GLboolean transpose, const GLfloat *value) {
        return gl_func->glUniformMatrix4fv(location, count, transpose, value);
    }
    inline GLuint glGetUniformBlockIndex(GLuint program, const GLchar *uniformBlockName) {
        return gl_func->glGetUniformBlockIndex(program, uniformBlockName);
    }
    inline void glUniformBlockBinding(GLuint program, GLuint uniformBlockIndex, GLuint uniformBlockBinding) {
        return gl_func->glUniformBlockBinding(program, uniformBlockIndex, uniformBlockBinding);
    }
    inline void glUniform4fv(GLint location, GLsizei count, const GLfloat *value) {
        return gl_func->glUniform4fv(location, count, value);
    }
    inline void glUniform3fv(GLint location, GLsizei count, const GLfloat *value) {
        return gl_func->glUniform3fv(location, count, value);
    }
    inline void glUniform2fv(GLint location, GLsizei count, const GLfloat *value) {
        return gl_func->glUniform2fv(location, count, value);
    }
    inline void glUniform1fv(GLint location, GLsizei count, const GLfloat *value) {
        return gl_func->glUniform1fv(location, count, value);
    }
    inline void glUniform1iv(GLint location, GLsizei count, const GLint *value) {
        return gl_func->glUniform1iv(location, count, value);
    }
    inline void glBlendFunc(GLenum sfactor, GLenum dfactor) { return gl_func->glBlendFunc(sfactor, dfactor); }
    inline void glDepthFunc(GLenum func) { return gl_func->glDepthFunc(func); }
    inline void glClearColor(GLfloat red, GLfloat green, GLfloat blue, GLfloat alpha) {
        return gl_func->glClearColor(red, green, blue, alpha);
    }
    inline void glClear(GLbitfield mask) { return gl_func->glClear(mask); }
    inline void glEnable(GLenum cap) { return gl_func->glEnable(cap); }
    inline GLuint glCreateShader(GLenum type) { return gl_func->glCreateShader(type); }
    inline void glShaderSource(GLuint shader, GLsizei count, const GLchar *const *string, const GLint *length) {
        return gl_func->glShaderSource(shader, count, string, length);
    }
    inline void glCompileShader(GLuint shader) { return gl_func->glCompileShader(shader); }
    inline void glGetShaderiv(GLuint shader, GLenum pname, GLint *params) {
        return gl_func->glGetShaderiv(shader, pname, params);
    }
    inline void glGetShaderInfoLog(GLuint shader, GLsizei bufSize, GLsizei *length, GLchar *infoLog) {
        return gl_func->glGetShaderInfoLog(shader, bufSize, length, infoLog);
    }
    inline GLuint glCreateProgram() { return gl_func->glCreateProgram(); }
    inline void glAttachShader(GLuint program, GLuint shader) { return gl_func->glAttachShader(program, shader); }
    inline void glLinkProgram(GLuint program) { return gl_func->glLinkProgram(program); }
    // check for linking errors
    inline void glGetProgramiv(GLuint program, GLenum pname, GLint *param) {
        return gl_func->glGetProgramiv(program, pname, param);
    }
    inline void glGetProgramInfoLog(GLuint program, GLsizei bufSize, GLsizei *length, GLchar *infoLog) {
        return gl_func->glGetProgramInfoLog(program, bufSize, length, infoLog);
    }
    inline void glDeleteShader(GLuint shader) { return gl_func->glDeleteShader(shader); }
    inline void updateContext() {
#ifdef USE_QT_BACKEDN
        ctx = OpenGLContext::currentContext();
#if defined(VERNON_OPENGL_ES3)
        gl_func = ctx->extraFunctions();
#else
        gl_func = QOpenGLVersionFunctionsFactory::get<OpenGLFunction>(ctx);
#endif
#else
        ctx = OpenGLContext::currentContext();
        gl_func = ctx->glFunction();
#endif
    }

private:
    OpenGLBackend() { updateContext(); }
    OpenGLContext *ctx;
    OpenGLFunction *gl_func;
};

} // namespace vernon

#define VernonOpenGLBackend vernon::OpenGLBackend::instance()

#endif