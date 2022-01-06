#ifndef MYOPENGLWIDGET_H
#define MYOPENGLWIDGET_H

#include <QOpenGLWidget>
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QFileDialog>
#include "Scene.h"
#include "basic_shape/triangle.h"
#include "voronoi/voronoi.h"

class MyOpenGLWidget: public QOpenGLWidget,protected QOpenGLFunctions{
public:
    explicit MyOpenGLWidget(QWidget *parent = nullptr): QOpenGLWidget(parent){
        scene = new Scene(width(), height());
        scene->setCurrentWindow(this);
        voro = new Voronoi();
    }
    void initializeGL() override{

        initializeOpenGLFunctions();
        glPointSize(10.0);
        glEnable(GL_DEPTH_TEST);
        QSurfaceFormat sf = QOpenGLContext::currentContext()->format();
        bool success = shaderProgram.addShaderFromSourceFile(QOpenGLShader::Vertex, "./shaders/triangle_vertex.shader");
         if (!success) {
             qDebug() << "shaderProgram addShaderFromSourceFile failed!" << shaderProgram.log();
             return;
         }

         success = shaderProgram.addShaderFromSourceFile(QOpenGLShader::Fragment, "./shaders/triangle_fragment.shader");
         if (!success) {
             qDebug() << "shaderProgram addShaderFromSourceFile failed!" << shaderProgram.log();
             return;
         }

         success = shaderProgram.link();
         if(!success) {
             qDebug() << "shaderProgram link failed!" << shaderProgram.log();
         }
    }
    void paintGL() override{
        qDebug()<<"paint";
        glClearColor(1.0f,1.0f,1.0f,1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        scene->render(shaderProgram);
        voro->genDVPair();
        voro->drawPoints(this, shaderProgram);
        voro->draw(this, shaderProgram);

    }
    void addObject(Object *obj);
    void get_uvmap();
    void set_delaunay(bool is_displayed);
    void set_voronoi(bool is_displayed);
    void set_points_count(int count);
    void set_smooth_level(int level, bool is_global);
    void resizeGL(int w, int h) override{
        qDebug()<<"resize";
        glViewport(0,0,w,h);
    }
    ~MyOpenGLWidget();
private:
    QOpenGLShaderProgram shaderProgram;
    Scene *scene;
    Voronoi *voro;
};

#endif // MYOPENGLWIDGET_H
