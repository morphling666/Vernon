#include "MyOpenGLWidget.h"
#include <chrono>

void shaderInit(QOpenGLShaderProgram &shader, QString vert, QString frag){
    bool success = shader.addShaderFromSourceFile(QOpenGLShader::Vertex, vert);
    if (!success) {
        qDebug() << "shaderProgram addShaderFromSourceFile failed!" << shader.log();
        return;
    }

    success = shader.addShaderFromSourceFile(QOpenGLShader::Fragment, frag);
    if (!success) {
        qDebug() << "shaderProgram addShaderFromSourceFile failed!" << shader.log();
        return;
    }

    success = shader.link();
    if(!success) {
        qDebug() << "shaderProgram link failed!" << shader.log();
    }
}

void MyOpenGLWidget::initializeGL(){

    initializeOpenGLFunctions();
    glPointSize(10.0);
    glEnable(GL_DEPTH_TEST);
    QSurfaceFormat sf = QOpenGLContext::currentContext()->format();
    shaderInit(vertexShader, "./shaders/default_vertex.vert", "./shaders/default_vertex.frag");
    shaderInit(edgeShader, "./shaders/default_edge.vert", "./shaders/default_edge.frag");
    shaderInit(faceShader, "./shaders/default.vert", "./shaders/default.frag");
    shaderInit(sceneShader, "./shaders/scene.vert", "./shaders/scene.frag");

}

void MyOpenGLWidget::transformInit(QOpenGLShaderProgram &shader){
    GLint projectionLoc = glGetUniformLocation(shader.programId(),"projection");
    GLint viewLoc = glGetUniformLocation(shader.programId(),"view");
    GLint modelLoc = glGetUniformLocation(shader.programId(),"model");
    glUniformMatrix4fv(projectionLoc,1,GL_FALSE,glm::value_ptr(projection));
    glUniformMatrix4fv(viewLoc,1,GL_FALSE,glm::value_ptr(view));
    glUniformMatrix4fv(modelLoc,1,GL_FALSE,glm::value_ptr(rotate));
}

void MyOpenGLWidget::paintGL(){

    glClearColor(0.8f,0.8f,0.8f,1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    //cout<<"paint"<<endl;
    voro->genDVPair();

    sceneShader.bind();
    transformInit(sceneShader);
    scene->render_default();
    sceneShader.release();

    vertexShader.bind();
    transformInit(vertexShader);
    scene->render_vertex(vertexShader);
    voro->drawPoints(this, vertexShader);
    vertexShader.release();

    edgeShader.bind();
    transformInit(edgeShader);
    scene->render_edge(edgeShader);
    voro->draw(this, edgeShader);
    edgeShader.release();

    faceShader.bind();
    transformInit(faceShader);
    scene->render_face(faceShader);

    faceShader.release();
}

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
//    Triangle *obj1 = new Triangle();
//    obj1->reconstruct_mesh(points_cloud_file);
//    scene->AddObject(obj1);
//    Triangle *obj2 = new Triangle();
//    obj2->reconstruct_mesh(points_cloud_file);
//    scene->AddObject(obj2);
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

void MyOpenGLWidget::keyPressEvent(QKeyEvent *event) {
    if(event->key() == Qt::Key_E){
        qDebug() << "e pressed";
        active = !active;
        int times=60;
        while(times){
            auto now = chrono::system_clock::now();
            auto ms = chrono::duration_cast<chrono::milliseconds>(now.time_since_epoch());
            timestamp = ms.count();
            //cout<<timestamp<<" "<<prev_timpstamp<<endl;
            if(timestamp - prev_timpstamp > (unsigned long long)20){
                scene->setMotion();
                repaint();
                --times;
                prev_timpstamp = timestamp;
                //cout<<times<<endl;
            }
            paintGL();
        }
    }
}

void MyOpenGLWidget::keyReleaseEvent(QKeyEvent *event) {
    if(event->key() == Qt::Key_E){
        qDebug() << "e released";
    }
    update();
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
