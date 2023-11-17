#pragma once
#ifndef VERNON_IMPL_QT_H
#define VERNON_IMPL_QT_H

#define USE_QT_BACKEDN 1

#ifdef USE_QT_BACKEDN

#include <QOpenGLFunctions>
#if defined (VERNON_OPENGL_ES3)
#include <QOpenGLExtraFunctions>
#else
#include <QOpenGLFunctions_3_3_Core>
#endif
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <QOpenGLVersionFunctionsFactory>

#if defined (VERNON_OPENGL_ES3)
typedef QOpenGLExtraFunctions VernonOpenGLFunctions;
#else
typedef QOpenGLFunctions_3_3_Core VernonOpenGLFunctions;
#endif
typedef QOpenGLContext VernonOpenGLContext;
typedef QOpenGLShaderProgram VernonOpenGLShaderProgram;

class OpenGLBackend {
public:
    static OpenGLBackend &instance() {
        static OpenGLBackend backend;
        return backend;
    }
    void glGenBuffers(GLsizei n, GLuint *buffers) {
        return gl_func->glGenBuffers(n, buffers);
    }
    void glBufferData(GLenum target, GLsizeiptr size, void *data, GLenum usage) {
        return gl_func->glBufferData(target, size, data, usage);
    }
    void glBindBuffer(GLenum target, GLuint buffer) {
        return gl_func->glBindBuffer(target, buffer);
    }
    void glDeleteBuffers(GLsizei n, const GLuint *buffers) {
        return gl_func->glDeleteBuffers(n, buffers);
    }
    void glGenVertexArrays(GLsizei n, GLuint *arrays) {
        return gl_func->glGenVertexArrays(n, arrays);
    }
    void glBindVertexArray(GLuint array) {
        return gl_func->glBindVertexArray(array);
    }
    void glVertexAttribPointer(GLuint index, GLint size, GLenum type, GLboolean normalized, GLsizei stride, const GLvoid *pointer) {
        return gl_func->glVertexAttribPointer(index, size, type, normalized, stride, pointer);
    }
    void glEnableVertexAttribArray(GLuint index) {
        return gl_func->glEnableVertexAttribArray(index);
    }
    void glDeleteVertexArrays(GLsizei n, const GLuint *arrays) {
        return gl_func->glDeleteVertexArrays(n, arrays);
    }
    void glDrawBuffers(GLsizei n, const GLenum *bufs) {
        return gl_func->glDrawBuffers(n, bufs); 
    }
    void glDrawArrays(GLenum mode, GLint first, GLsizei count) {
        return gl_func->glDrawArrays(mode, first, count);
    }
    void glDrawElements(GLenum mode, GLsizei count, GLenum type, const GLvoid *indices) {
        return gl_func->glDrawElements(mode, count, type, indices);
    }
    void glGenFramebuffers(GLsizei n, GLuint *framebuffers) {
        return gl_func->glGenFramebuffers(n, framebuffers);
    }
    void glBindFramebuffer(GLenum target, GLuint framebuffer) {
        return gl_func->glBindFramebuffer(target, framebuffer);
    }
    void glFramebufferTexture(GLenum target, GLenum attachment, GLuint texture, GLint level) {
        return gl_func->glFramebufferTexture(target, attachment, texture, level);
    }
    GLenum glCheckFramebufferStatus(GLenum target) {
        return gl_func->glCheckFramebufferStatus(target);
    }
    void glDeleteFramebuffers(GLsizei n, const GLuint *framebuffers) {
        return gl_func->glDeleteFramebuffers(n, framebuffers);
    }
    void glGenRenderbuffers(GLsizei n, GLuint *renderbuffers) {
        return gl_func->glGenRenderbuffers(n, renderbuffers);
    }
    void glBindRenderbuffer(GLenum target, GLuint renderbuffer) {
        return gl_func->glBindRenderbuffer(target, renderbuffer);
    }
    void glRenderbufferStorage(GLenum target, GLenum internalformat, GLsizei width, GLsizei height) {
        return gl_func->glRenderbufferStorage(target, internalformat, width, height);
    }
    void glFramebufferRenderbuffer(GLenum target, GLenum attachment, GLenum renderbuffertarget, GLuint renderbuffer) {
        return gl_func->glFramebufferRenderbuffer(target, attachment, renderbuffertarget, renderbuffer);
    }
    void glDeleteRenderbuffers(GLsizei n, const GLuint *renderbuffers) {
        return gl_func->glDeleteRenderbuffers(n, renderbuffers);
    }
    void glGenerateMipmap(GLenum target) {
        return gl_func->glGenerateMipmap(target);
    }
    void glGenTextures(GLsizei n, GLuint *textures) {
        return gl_func->glGenTextures(n ,textures);
    }
    void glDeleteTextures(GLsizei n, const GLuint *textures) {
        return gl_func->glDeleteTextures(n ,textures);
    }
    void glActiveTexture(GLenum texture) {
        return gl_func->glActiveTexture(texture);
    }
    void glBindTexture(GLenum target, GLuint texture) {
        return gl_func->glBindTexture(target, texture);
    }
    void glTexImage1D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLint border, GLenum format, GLenum type, const GLvoid *pixels) {
#if defined (VERNON_OPENGL_ES3)
        return gl_func->glTexImage2D(target, level, internalformat, width, 1, border, format, type, pixels);
#else
        return gl_func->glTexImage1D(target, level, internalformat, width, border, format, type, pixels);
#endif
    }
    void glTexImage2D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLint border, GLenum format, GLenum type, const GLvoid *pixels) {
        return gl_func->glTexImage2D(target, level, internalformat, width, height, border, format, type, pixels);
    }
    void glTexImage3D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLsizei depth, GLint border, GLenum format, GLenum type, const GLvoid *pixels) {
        return gl_func->glTexImage3D(target, level, internalformat, width, height, depth, border, format, type, pixels);
    }
    void glTexParameteri(GLenum target, GLenum pname, GLint param) {
        return gl_func->glTexParameteri(target, pname, param);
    }
    void glViewport(GLint x, GLint y, GLsizei width, GLsizei height) {
        return gl_func->glViewport(x, y, width, height);
    }
    GLint glGetUniformLocation(GLuint program, const GLchar *name) {
        return gl_func->glGetUniformLocation(program, name);
    }
    void glUniformMatrix4fv(GLint location, GLsizei count, GLboolean transpose, const GLfloat *value) {
        return gl_func->glUniformMatrix4fv(location, count, transpose, value);
    }
    GLuint glGetUniformBlockIndex(GLuint program, const GLchar *uniformBlockName) {
        return gl_func->glGetUniformBlockIndex(program, uniformBlockName);
    }
    void glUniformBlockBinding(GLuint program, GLuint uniformBlockIndex, GLuint uniformBlockBinding) {
        return gl_func->glUniformBlockBinding(program, uniformBlockIndex, uniformBlockBinding);
    }
    void glUniform4fv(GLint location, GLsizei count, const GLfloat *value) {
        return gl_func->glUniform4fv(location, count, value);
    }
    void glUniform3fv(GLint location, GLsizei count, const GLfloat *value) {
        return gl_func->glUniform3fv(location, count, value);
    }
    void glUniform2fv(GLint location, GLsizei count, const GLfloat *value) {
        return gl_func->glUniform2fv(location, count, value);
    }
    void glUniform1fv(GLint location, GLsizei count, const GLfloat *value) {
        return gl_func->glUniform1fv(location, count, value);
    }
    void glUniform1iv(GLint location, GLsizei count, const GLint *value) {
        return gl_func->glUniform1iv(location, count, value);
    }
    void glBlendFunc(GLenum sfactor, GLenum dfactor) {
        return gl_func->glBlendFunc(sfactor, dfactor);
    }
    void glDepthFunc(GLenum func) {
        return gl_func->glDepthFunc(func);
    }
    void glClearColor(GLfloat red, GLfloat green, GLfloat blue, GLfloat alpha) {
        return gl_func->glClearColor(red, green, blue, alpha);
    }
    void glClear(GLbitfield mask) {
        return gl_func->glClear(mask);
    }
    void glEnable(GLenum cap) {
        return gl_func->glEnable(cap);
    }
    void updateContext() {
        ctx = VernonOpenGLContext::currentContext();
#if defined (VERNON_OPENGL_ES3)
        gl_func = ctx->extraFunctions();
#else
        gl_func = QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(ctx);
        #endif
    }
private:
    OpenGLBackend() {
        updateContext();
    }
    VernonOpenGLContext *ctx;
    VernonOpenGLFunctions *gl_func;
};

#define VernonOpenGLBackend OpenGLBackend::instance()
class VernonOpenGLWidget : public QOpenGLWidget, protected VernonOpenGLFunctions {
public:
    VernonOpenGLWidget(QWidget *parent = nullptr) : QOpenGLWidget(parent) {
    }
    void shareContextWith(VernonOpenGLWidget *widget) {
        context()->setShareContext(widget->context());
    }
    ~VernonOpenGLWidget() { }
};

#endif

#endif
