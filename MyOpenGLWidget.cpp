#include "MyOpenGLWidget.h"

void MyOpenGLWidget::addObject(string &filename){
    Triangle *obj = new Triangle(filename);
    scene->AddObject(obj);
    update();
}

void MyOpenGLWidget::setRenderMode(int mode){
    scene->setRenderMode(mode);
    update();
}

void MyOpenGLWidget::reconstruct_mesh(std::string &points_cloud_file){
    Triangle *obj = new Triangle();
    obj->reconstruct_mesh(points_cloud_file);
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

void MyOpenGLWidget::set_level_of_detail(int level){
    scene->genLOD(level);
    update();
}

void MyOpenGLWidget::mousePressEvent(QMouseEvent * event){
    if(event->button() == Qt::LeftButton){
        press_pos = event->position();
        qDebug() << "press: "<<press_pos.x()<<", "<<press_pos.y();
    }
}

void MyOpenGLWidget::mouseMoveEvent(QMouseEvent * event){
    if(event->buttons() == Qt::LeftButton){
        QPointF offset = event->position() - press_pos;
        float angleX = offset.y()*2.0f/this->height();
        float angleY = offset.x()*2.0f/this->width();
        rotate = glm::rotate(rotate, angleX, glm::vec3(1.0f,0.0f,0.0f));
        rotate = glm::rotate(rotate, angleY, glm::vec3(0.0f,1.0f,0.0f));
        press_pos = event->position();
        update();
    }
}

void MyOpenGLWidget::wheelEvent(QWheelEvent *event){
    view = glm::translate(view, glm::vec3(0.0f, 0.0f, event->angleDelta().y()/100.0f));
    update();
}

void MyOpenGLWidget::generate_sphere(){
    Triangle *obj = new Triangle();
    obj->generateShpere();
    scene->AddObject(obj);
    update();
}

MyOpenGLWidget::~MyOpenGLWidget(){
    delete scene;
    delete voro;
    //delete sphere;
}
