#pragma once
#ifndef OPENGL_WRAPPER_H
#define OPENGL_WRAPPER_H

#include "common.h"

namespace vernon {

// void glGenBuffers(GLsizei n, GLuint *buffers);

// void glBufferData(GLenum target, GLsizeiptr size, void *data, GLenum usage);

// void glBindBuffer(GLenum target, GLuint buffer);

// void glDeleteBuffers(GLsizei n, const GLuint *buffers);

// void glGenVertexArrays(GLsizei n, GLuint *arrays);

// void glBindVertexArray(GLuint array);

// void glVertexAttribPointer(GLuint index, GLint size, GLenum type, GLboolean normalized, GLsizei stride,
//                                 const GLvoid *pointer);

// void glEnableVertexAttribArray(GLuint index);

// void glDeleteVertexArrays(GLsizei n, const GLuint *arrays);

// void glDrawBuffers(GLsizei n, const GLenum *bufs);

// void glDrawArrays(GLenum mode, GLint first, GLsizei count);

// void glDrawElements(GLenum mode, GLsizei count, GLenum type, const GLvoid *indices);

// void glGenFramebuffers(GLsizei n, GLuint *framebuffers);

// void glBindFramebuffer(GLenum target, GLuint framebuffer);

// void glFramebufferTexture(GLenum target, GLenum attachment, GLuint texture, GLint level);

// GLenum glCheckFramebufferStatus(GLenum target);

// void glDeleteFramebuffers(GLsizei n, const GLuint *framebuffers);

// void glGenRenderbuffers(GLsizei n, GLuint *renderbuffers);

// void glBindRenderbuffer(GLenum target, GLuint renderbuffer);

// void glRenderbufferStorage(GLenum target, GLenum internalformat, GLsizei width, GLsizei height);

// void glFramebufferRenderbuffer(GLenum target, GLenum attachment, GLenum renderbuffertarget,
//                                     GLuint renderbuffer);

// void glDeleteRenderbuffers(GLsizei n, const GLuint *renderbuffers);

// void glGenerateMipmap(GLenum target);

// void glGenTextures(GLsizei n, GLuint *textures);

// void glDeleteTextures(GLsizei n, const GLuint *textures);

// void glActiveTexture(GLenum texture);

// void glBindTexture(GLenum target, GLuint texture);

// void glTexImage1D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLint border,
//                         GLenum format, GLenum type, const GLvoid *pixels);

// void glTexImage2D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height,
//                         GLint border, GLenum format, GLenum type, const GLvoid *pixels);

// void glTexImage3D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height,
//                         GLsizei depth, GLint border, GLenum format, GLenum type, const GLvoid *pixels);

// void glTexParameteri(GLenum target, GLenum pname, GLint param);

// void glViewport(GLint x, GLint y, GLsizei width, GLsizei height);

// GLint glGetUniformLocation(GLuint program, const GLchar *name);

// void glUniformMatrix4fv(GLint location, GLsizei count, GLboolean transpose, const GLfloat *value);

// GLuint glGetUniformBlockIndex(GLuint program, const GLchar *uniformBlockName);

// void glUniformBlockBinding(GLuint program, GLuint uniformBlockIndex, GLuint uniformBlockBinding);

// void glUniform4fv(GLint location, GLsizei count, const GLfloat *value);

// void glUniform3fv(GLint location, GLsizei count, const GLfloat *value);

// void glUniform2fv(GLint location, GLsizei count, const GLfloat *value);

// void glUniform1fv(GLint location, GLsizei count, const GLfloat *value);

// void glUniform1iv(GLint location, GLsizei count, const GLint *value);

// void glBlendFunc(GLenum sfactor, GLenum dfactor);

// void glDepthFunc(GLenum func);

// void glClearColor(GLfloat red, GLfloat green, GLfloat blue, GLfloat alpha);

// void glClear(GLbitfield mask);

// void glEnable(GLenum cap);

// GLuint glCreateShader(GLenum type);

// void glShaderSource(GLuint shader, GLsizei count, const GLchar *const *string, const GLint *length);

// void glCompileShader(GLuint shader);

// void glGetShaderiv(GLuint shader, GLenum pname, GLint *params);

// void glGetShaderInfoLog(GLuint shader, GLsizei bufSize, GLsizei *length, GLchar *infoLog);

// GLuint glCreateProgram();

// void glAttachShader(GLuint program, GLuint shader);

// void glLinkProgram(GLuint program);
// // check for linking errors
// void glGetProgramiv(GLuint program, GLenum pname, GLint *param);

// void glGetProgramInfoLog(GLuint program, GLsizei bufSize, GLsizei *length, GLchar *infoLog);

// void glDeleteShader(GLuint shader);

} // namespace vernon
#endif