#include "opengl_wrapper.h"
#include "backends/OpenGL/opengl_impl.h"

namespace vernon {

void glGenBuffers(GLsizei n, GLuint *buffers) { return ::glGenBuffers(n, buffers); }

void glBufferData(GLenum target, GLsizeiptr size, void *data, GLenum usage) {
    return ::glBufferData(target, size, data, usage);
}

void glBindBuffer(GLenum target, GLuint buffer) { return ::glBindBuffer(target, buffer); }
void glDeleteBuffers(GLsizei n, const GLuint *buffers) { return ::glDeleteBuffers(n, buffers); }
void glGenVertexArrays(GLsizei n, GLuint *arrays) { return ::glGenVertexArrays(n, arrays); }
void glBindVertexArray(GLuint array) { return ::glBindVertexArray(array); }
void glVertexAttribPointer(GLuint index, GLint size, GLenum type, GLboolean normalized, GLsizei stride,
                           const GLvoid *pointer) {
    return ::glVertexAttribPointer(index, size, type, normalized, stride, pointer);
}
void glEnableVertexAttribArray(GLuint index) { return ::glEnableVertexAttribArray(index); }
void glDeleteVertexArrays(GLsizei n, const GLuint *arrays) { return ::glDeleteVertexArrays(n, arrays); }
void glDrawBuffers(GLsizei n, const GLenum *bufs) { return ::glDrawBuffers(n, bufs); }
void glDrawArrays(GLenum mode, GLint first, GLsizei count) { return ::glDrawArrays(mode, first, count); }
void glDrawElements(GLenum mode, GLsizei count, GLenum type, const GLvoid *indices) {
    return ::glDrawElements(mode, count, type, indices);
}
void glGenFramebuffers(GLsizei n, GLuint *framebuffers) { return ::glGenFramebuffers(n, framebuffers); }
void glBindFramebuffer(GLenum target, GLuint framebuffer) { return ::glBindFramebuffer(target, framebuffer); }
void glFramebufferTexture(GLenum target, GLenum attachment, GLuint texture, GLint level) {
    return ::glFramebufferTexture(target, attachment, texture, level);
}
GLenum glCheckFramebufferStatus(GLenum target) { return ::glCheckFramebufferStatus(target); }
void glDeleteFramebuffers(GLsizei n, const GLuint *framebuffers) { return ::glDeleteFramebuffers(n, framebuffers); }
void glGenRenderbuffers(GLsizei n, GLuint *renderbuffers) { return ::glGenRenderbuffers(n, renderbuffers); }
void glBindRenderbuffer(GLenum target, GLuint renderbuffer) { return ::glBindRenderbuffer(target, renderbuffer); }
void glRenderbufferStorage(GLenum target, GLenum internalformat, GLsizei width, GLsizei height) {
    return ::glRenderbufferStorage(target, internalformat, width, height);
}
void glFramebufferRenderbuffer(GLenum target, GLenum attachment, GLenum renderbuffertarget, GLuint renderbuffer) {
    return ::glFramebufferRenderbuffer(target, attachment, renderbuffertarget, renderbuffer);
}
void glDeleteRenderbuffers(GLsizei n, const GLuint *renderbuffers) { return ::glDeleteRenderbuffers(n, renderbuffers); }
void glGenerateMipmap(GLenum target) { return ::glGenerateMipmap(target); }
void glGenTextures(GLsizei n, GLuint *textures) { return ::glGenTextures(n, textures); }
void glDeleteTextures(GLsizei n, const GLuint *textures) { return ::glDeleteTextures(n, textures); }
void glActiveTexture(GLenum texture) { return ::glActiveTexture(texture); }
void glBindTexture(GLenum target, GLuint texture) { return ::glBindTexture(target, texture); }
void glTexImage1D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLint border, GLenum format,
                  GLenum type, const GLvoid *pixels) {
#if defined(VERNON_OPENGL_ES3)
    return ::glTexImage2D(target, level, internalformat, width, 1, border, format, type, pixels);
#else
    return ::glTexImage1D(target, level, internalformat, width, border, format, type, pixels);
#endif
}
void glTexImage2D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLint border,
                  GLenum format, GLenum type, const GLvoid *pixels) {
    return ::glTexImage2D(target, level, internalformat, width, height, border, format, type, pixels);
}
void glTexImage3D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLsizei depth,
                  GLint border, GLenum format, GLenum type, const GLvoid *pixels) {
    return ::glTexImage3D(target, level, internalformat, width, height, depth, border, format, type, pixels);
}
void glTexParameteri(GLenum target, GLenum pname, GLint param) { return ::glTexParameteri(target, pname, param); }
void glViewport(GLint x, GLint y, GLsizei width, GLsizei height) { return ::glViewport(x, y, width, height); }
GLint glGetUniformLocation(GLuint program, const GLchar *name) { return ::glGetUniformLocation(program, name); }
void glUniformMatrix4fv(GLint location, GLsizei count, GLboolean transpose, const GLfloat *value) {
    return ::glUniformMatrix4fv(location, count, transpose, value);
}
GLuint glGetUniformBlockIndex(GLuint program, const GLchar *uniformBlockName) {
    return ::glGetUniformBlockIndex(program, uniformBlockName);
}
void glUniformBlockBinding(GLuint program, GLuint uniformBlockIndex, GLuint uniformBlockBinding) {
    return ::glUniformBlockBinding(program, uniformBlockIndex, uniformBlockBinding);
}
void glUniform4fv(GLint location, GLsizei count, const GLfloat *value) {
    return ::glUniform4fv(location, count, value);
}
void glUniform3fv(GLint location, GLsizei count, const GLfloat *value) {
    return ::glUniform3fv(location, count, value);
}
void glUniform2fv(GLint location, GLsizei count, const GLfloat *value) {
    return ::glUniform2fv(location, count, value);
}
void glUniform1fv(GLint location, GLsizei count, const GLfloat *value) {
    return ::glUniform1fv(location, count, value);
}
void glUniform1iv(GLint location, GLsizei count, const GLint *value) { return ::glUniform1iv(location, count, value); }
void glBlendFunc(GLenum sfactor, GLenum dfactor) { return ::glBlendFunc(sfactor, dfactor); }
void glDepthFunc(GLenum func) { return ::glDepthFunc(func); }
void glClearColor(GLfloat red, GLfloat green, GLfloat blue, GLfloat alpha) {
    return ::glClearColor(red, green, blue, alpha);
}
void glClear(GLbitfield mask) { return ::glClear(mask); }
void glEnable(GLenum cap) { return ::glEnable(cap); }
GLuint glCreateShader(GLenum type) { return ::glCreateShader(type); }
void glShaderSource(GLuint shader, GLsizei count, const GLchar *const *string, const GLint *length) {
    return ::glShaderSource(shader, count, string, length);
}
void glCompileShader(GLuint shader) { return ::glCompileShader(shader); }
void glGetShaderiv(GLuint shader, GLenum pname, GLint *params) { return ::glGetShaderiv(shader, pname, params); }
void glGetShaderInfoLog(GLuint shader, GLsizei bufSize, GLsizei *length, GLchar *infoLog) {
    return ::glGetShaderInfoLog(shader, bufSize, length, infoLog);
}
GLuint glCreateProgram() { return ::glCreateProgram(); }
void glAttachShader(GLuint program, GLuint shader) { return ::glAttachShader(program, shader); }
void glLinkProgram(GLuint program) { return ::glLinkProgram(program); }
// check for linking errors
void glGetProgramiv(GLuint program, GLenum pname, GLint *param) { return ::glGetProgramiv(program, pname, param); }
void glGetProgramInfoLog(GLuint program, GLsizei bufSize, GLsizei *length, GLchar *infoLog) {
    return ::glGetProgramInfoLog(program, bufSize, length, infoLog);
}
void glDeleteShader(GLuint shader) { return ::glDeleteShader(shader); }

} // namespace vernon