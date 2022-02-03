#ifndef MYOPENGLWIDGET_H
#define MYOPENGLWIDGET_H

#include <QOpenGLWidget>
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QFileDialog>
#include <QKeyEvent>
#include "Scene.h"
#include "basic_shape/triangle.h"
#include "voronoi/voronoi.h"
#include "utils/marching_cubes.h"
#include "utils/kdtree.h"
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

class MyOpenGLWidget: public QOpenGLWidget,protected QOpenGLFunctions{
public:
    explicit MyOpenGLWidget(QWidget *parent = nullptr): QOpenGLWidget(parent){
        scene = new Scene(width(), height());
        scene->setCurrentWindow(this);
        voro = new Voronoi();
        setFocusPolicy(Qt::StrongFocus);
        projection = glm::mat4(1.0f);
        //float ratio = (float)this->width() / this->height();
        float ratio = 1.0f;
        projection = glm::perspective(glm::radians(45.0f), ratio, 0.1f, 100.0f);
        view = glm::mat4(1.0f);
        view = glm::translate(view, glm::vec3(0.0f, -0.1f, -3.0f));
        rotate = glm::mat4(1.0f);
        Eigen::Vector3f pos(0, 20, 20);
        Eigen::Vector3f intensity(500,500,500);

        Light default_light(intensity, pos);
        scene->AddLight(default_light);

        vector<Eigen::Vector3f> v;
        v.emplace_back(Eigen::Vector3f(6.27, 5.50, 0.0));
        v.emplace_back(Eigen::Vector3f(1.24, -2.86, 0.0));
        v.emplace_back(Eigen::Vector3f(17.05, -12.79, 0.0));
        v.emplace_back(Eigen::Vector3f(-6.88, -5.40, 0.0));
        v.emplace_back(Eigen::Vector3f(-2.96, -0.5, 0.0));
        v.emplace_back(Eigen::Vector3f(7.75, -22.68, 0.0));
        v.emplace_back(Eigen::Vector3f(10.8, -5.03, 0.0));
        v.emplace_back(Eigen::Vector3f(-4.6, -10.55, 0.0));
        v.emplace_back(Eigen::Vector3f(-4.96, 12.61, 0.0));
        v.emplace_back(Eigen::Vector3f(1.75, 12.26, 0.0));
        v.emplace_back(Eigen::Vector3f(15.31, -13.16, 0.0));
        v.emplace_back(Eigen::Vector3f(7.83, 15.70, 0.0));
        v.emplace_back(Eigen::Vector3f(14.63, -0.35, 0.0));
        KdTree tree(v);
        tree.printNode();
        Eigen::Vector3f node(6.27,5.50,0.0);
        tree.kNN(3, node);
    }
    void initializeGL() override{

        initializeOpenGLFunctions();
        glPointSize(10.0);
        glEnable(GL_DEPTH_TEST);
        QSurfaceFormat sf = QOpenGLContext::currentContext()->format();
        bool success = shaderProgram.addShaderFromSourceFile(QOpenGLShader::Vertex, "./shaders/default.vert");
        if (!success) {
         qDebug() << "shaderProgram addShaderFromSourceFile failed!" << shaderProgram.log();
         return;
        }

        success = shaderProgram.addShaderFromSourceFile(QOpenGLShader::Fragment, "./shaders/default.frag");
        if (!success) {
         qDebug() << "shaderProgram addShaderFromSourceFile failed!" << shaderProgram.log();
         return;
        }

        success = shaderProgram.link();
        if(!success) {
         qDebug() << "shaderProgram link failed!" << shaderProgram.log();
        }
        success = sceneShader.addShaderFromSourceFile(QOpenGLShader::Vertex, "./shaders/scene.vert");
        if (!success) {
         qDebug() << "sceneShader addShaderFromSourceFile failed!" << sceneShader.log();
         return;
        }

        success = sceneShader.addShaderFromSourceFile(QOpenGLShader::Fragment, "./shaders/scene.frag");
        if (!success) {
          qDebug() << "sceneShader addShaderFromSourceFile failed!" << sceneShader.log();
          return;
        }

        success = sceneShader.link();
        if(!success) {
          qDebug() << "sceneShader link failed!" << sceneShader.log();
        }

    }
    void paintGL() override{

        glClearColor(0.8f,0.8f,0.8f,1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        sceneShader.bind();
        GLint projectionLoc = glGetUniformLocation(sceneShader.programId(),"projection");
        GLint viewLoc = glGetUniformLocation(sceneShader.programId(),"view");
        GLint modelLoc = glGetUniformLocation(sceneShader.programId(),"model");
        glUniformMatrix4fv(projectionLoc,1,GL_FALSE,glm::value_ptr(projection));
        glUniformMatrix4fv(viewLoc,1,GL_FALSE,glm::value_ptr(view));
        glUniformMatrix4fv(modelLoc,1,GL_FALSE,glm::value_ptr(rotate));
        scene->render_default();
        sceneShader.release();

        shaderProgram.bind();
        projectionLoc = glGetUniformLocation(shaderProgram.programId(),"projection");
        viewLoc = glGetUniformLocation(shaderProgram.programId(),"view");
        modelLoc = glGetUniformLocation(shaderProgram.programId(),"model");
        glUniformMatrix4fv(projectionLoc,1,GL_FALSE,glm::value_ptr(projection));
        glUniformMatrix4fv(viewLoc,1,GL_FALSE,glm::value_ptr(view));
        glUniformMatrix4fv(modelLoc,1,GL_FALSE,glm::value_ptr(rotate));
        scene->render(shaderProgram);
        voro->genDVPair();
        voro->drawPoints(this, shaderProgram);
        voro->draw(this, shaderProgram);
        shaderProgram.release();

    }
    void mousePressEvent(QMouseEvent * event) override;
    void mouseMoveEvent(QMouseEvent * event) override;
    void wheelEvent(QWheelEvent * event) override;
    void addObject(string &filename);
    void setRenderMode(int mode);
    void reconstruct_mesh(std::string &points_cloud_file);
    void get_uvmap();
    void set_delaunay(bool is_displayed);
    void set_voronoi(bool is_displayed);
    void set_points_count(int count);
    void set_smooth_level(int level, bool is_global);
    void set_level_of_detail(int level);
    void generate_sphere();
    void resizeGL(int w, int h) override{
        glViewport(0,0,w,h);
    }
    ~MyOpenGLWidget();
private:
    QOpenGLShaderProgram shaderProgram;
    QOpenGLShaderProgram sceneShader;
    Scene *scene;
    Voronoi *voro;
    QPointF press_pos;
    glm::mat4x4 projection;
    glm::mat4x4 view;
    glm::mat4x4 rotate;
};

#endif // MYOPENGLWIDGET_H
