#pragma once
#ifndef VERNON_OPENGL_WINDOW_H
#define VERNON_OPENGL_WINDOW_H

#ifdef USE_QT_BACKEDN
#include <QOpenGLWidget>
#else
#define GL_SILENCE_DEPRECATION
#if defined(IMGUI_IMPL_OPENGL_ES2)
#include <GLES2/gl2.h>
#endif

#endif

namespace Vernon {

#ifdef USE_QT_BACKEDN

typedef QOpenGLWidget VisualWindow;

#endif

} // namespace Vernon

#endif