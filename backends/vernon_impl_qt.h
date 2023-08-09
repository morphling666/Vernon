#pragma once
#include <OpenGL/OpenGL.h>
#include <QtGui/qopenglcontext.h>
#include <QtGui/qopenglcontext_platform.h>
#include <unordered_set>
#ifndef VERNON_IMPL_QT_H
#define VERNON_IMPL_QT_H

#define USE_QT_BACKEDN 1

#ifdef USE_QT_BACKEDN

#include <QWidget>
#include <QOpenGLFunctions>
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <QOpenGLVersionFunctionsFactory>

class VernonWidget : public QWidget {
public:
    VernonWidget(QWidget *parent = nullptr) : QWidget(parent) {
        mouse_press_handler = [&](QMouseEvent *event) {
            QWidget::mousePressEvent(event);
        };
        mouse_release_handler = [&](QMouseEvent *event) {
            QWidget::mouseReleaseEvent(event);
        };
        mouse_move_handler = [&](QMouseEvent *event) {
            QWidget::mouseMoveEvent(event);
        };
        key_press_handler = [&](QKeyEvent *event) {
            QWidget::keyPressEvent(event);
        };
        key_release_handler = [&](QKeyEvent *event) {
            QWidget::keyReleaseEvent(event);
        };
        wheel_handler = [&](QWheelEvent *event) {
            QWidget::wheelEvent(event);
        };
        paint_handler = [&](QPaintEvent *event) {
            QWidget::paintEvent(event);
        };
    }
    std::function<void(QMouseEvent *)> mouse_press_handler;
    std::function<void(QMouseEvent *)> mouse_release_handler;
    std::function<void(QMouseEvent *)> mouse_move_handler;
    std::function<void(QKeyEvent *)> key_press_handler;
    std::function<void(QKeyEvent *)> key_release_handler;
    std::function<void(QWheelEvent *)> wheel_handler;
    std::function<void(QPaintEvent *)> paint_handler;

protected:
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void paintEvent(QPaintEvent *event) override;
};

typedef QOpenGLFunctions_3_3_Core VernonOpenGLFunctions;
typedef QOpenGLContext VernonOpenGLContext;

class OpenGLBackend {
public:
    static OpenGLBackend &instance() {
        static OpenGLBackend backend;
        return backend;
    }
    void glGenBuffers(GLsizei n, GLuint *buffers) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glGenBuffers(n, buffers);
    }
    void glBufferData(GLenum target, GLsizeiptr size, void *data, GLenum usage) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glBufferData(target, size, data, usage);
    }
    void glBindBuffer(GLenum target, GLuint buffer) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glBindBuffer(target, buffer);
    }
    void glDeleteBuffers(GLsizei n, const GLuint *buffers) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glDeleteBuffers(n, buffers);
    }
    void glGenVertexArrays(GLsizei n, GLuint *arrays) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glGenVertexArrays(n, arrays);
    }
    void glBindVertexArray(GLuint array) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glBindVertexArray(array);
    }
    void glVertexAttribPointer(GLuint index, GLint size, GLenum type, GLboolean normalized, GLsizei stride, const GLvoid *pointer) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glVertexAttribPointer(index, size, type, normalized, stride, pointer);
    }
    void glEnableVertexAttribArray(GLuint index) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glEnableVertexAttribArray(index);
    }
    void glDeleteVertexArrays(GLsizei n, const GLuint *arrays) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glDeleteVertexArrays(n, arrays);
    }
    void glDrawArrays(GLenum mode, GLint first, GLsizei count) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glDrawArrays(mode, first, count);
    }
    void glDrawElements(GLenum mode, GLsizei count, GLenum type, const GLvoid *indices) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glDrawElements(mode, count, type, indices);
    }
    void glGenFramebuffers(GLsizei n, GLuint *framebuffers) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glGenFramebuffers(n, framebuffers);
    }
    void glDeleteFramebuffers(GLsizei n, const GLuint *framebuffers) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glDeleteFramebuffers(n, framebuffers);
    }
    void glGenRenderbuffers(GLsizei n, GLuint *renderbuffers) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glGenRenderbuffers(n, renderbuffers);
    }
    void glDeleteRenderbuffers(GLsizei n, const GLuint *renderbuffers) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glDeleteRenderbuffers(n, renderbuffers);
    }
    void glGenerateMipmap(GLenum target) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glGenerateMipmap(target);
    }
    void glGenTextures(GLsizei n, GLuint *textures) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glGenTextures(n ,textures);
    }
    void glDeleteTextures(GLsizei n, const GLuint *textures) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glDeleteTextures(n ,textures);
    }
    void glActiveTexture(GLenum texture) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glActiveTexture(texture);
    }
    void glBindTexture(GLenum target, GLuint texture) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glBindTexture(target, texture);
    }
    void glViewport(GLint x, GLint y, GLsizei width, GLsizei height) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glViewport(x, y, width, height);
    }
    void glBlendFunc(GLenum sfactor, GLenum dfactor) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glBlendFunc(sfactor, dfactor);
    }
    void glDepthFunc(GLenum func) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glDepthFunc(func);
    }
    void glClearColor(GLfloat red, GLfloat green, GLfloat blue, GLfloat alpha) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glClearColor(red, green, blue, alpha);
    }
    void glClear(GLbitfield mask) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glClear(mask);
    }
    void glEnable(GLenum cap) {
        return QOpenGLVersionFunctionsFactory::get<VernonOpenGLFunctions>(VernonOpenGLContext::currentContext())->glEnable(cap);
    }
};

class VernonOpenGLWidget : public QOpenGLWidget, protected VernonOpenGLFunctions {
public:
    VernonOpenGLWidget(QWidget *parent = nullptr) : QOpenGLWidget(parent) {
    }
    void shareContextWith(VernonOpenGLWidget *widget) {
        context()->setShareContext(widget->context());
    }
    ~VernonOpenGLWidget() { }
};

class VernonVisualContext {

};

#endif

#endif