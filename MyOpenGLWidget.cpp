#include "MyOpenGLWidget.h"

void MyOpenGLWidget::addObject(Object *obj){
    scene->AddObject(obj);
    update();
}
void MyOpenGLWidget::get_uvmap(){
    scene->get_uv();
    update();
}

void MyOpenGLWidget::set_delaunay(bool is_displayed){
    qDebug() << "set delaunay: " << is_displayed;
    voro->setDisplay(is_displayed, DELAUNAY);
    update();
}

void MyOpenGLWidget::set_voronoi(bool is_displayed){
    qDebug() << "set voronoi: " << is_displayed;
    voro->setDisplay(is_displayed, VORONOI);
    update();
}
void MyOpenGLWidget::set_points_count(int count){
    qDebug() << "set points number: " << count;
    voro->genRandomPoint(this, count);
    update();
}

void MyOpenGLWidget::set_smooth_level(int level, bool is_global){
    scene->smooth(level, is_global);
    update();
}

MyOpenGLWidget::~MyOpenGLWidget(){
    delete scene;
    delete voro;
}
