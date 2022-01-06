#include "mainwindow.h"

#include <QApplication>
#include <iostream>
//#include "Shader.h"
//#include "basic_shape/cube.h"
//#include "basic_shape/curve.h"
//#include "basic_shape/triangle.h"
//#include "basic_shape/mesh/mesh.h"
//#include "Scene.h"
//#include <unistd.h>
#include <MyOpenGLWidget.h>
using namespace std;

const unsigned int SCR_WIDTH =700;
const unsigned int SCR_HEIGHT = 600;

//Scene scene;

//void error_reporter(int error, const char * description){
//	cerr<<"Error Number:"<<error<<", "<<description<<endl;
//}

//void framebuffer_size_callback(GLFWwindow *window,int width,int height){
//    glViewport(0,0,width,height);
//}
//void processInput(GLFWwindow *window){
//    if(glfwGetKey(window,GLFW_KEY_ESCAPE) == GLFW_PRESS){
//        glfwSetWindowShouldClose(window, true);
//    }
//}

//void mouse_button_callback(GLFWwindow *window, int button, int action, int mods){
//	scene.SceneButtonCallback(window, button, action, mods);
//}
int main(int argc, char *argv[])
{
    QApplication a(argc, argv);

    QSurfaceFormat format;
    format.setDepthBufferSize(32);
    format.setMajorVersion(3);
    format.setMinorVersion(2);
    format.setProfile(QSurfaceFormat::CoreProfile);
    QSurfaceFormat::setDefaultFormat(format);

    MainWindow w;
    w.show();
//    char *current_path = getcwd(NULL, 0);
//    glfwSetErrorCallback(error_reporter);
//    if(!glfwInit()){
//        cerr<<"glfw init fail!"<<endl;
//        return -1;
//    }
//    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,3);
//    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,3);
//    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
//#ifdef __APPLE__
//    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
//#endif
//    //Create window
//    GLFWwindow *window = glfwCreateWindow(SCR_WIDTH, SCR_HEIGHT, "Canvas", NULL, NULL);
//    if(window == NULL){
//        std::cout << "Failed to create window" << std::endl;
//        glfwTerminate();
//        return -1;
//    }
//    glfwMakeContextCurrent(window);
//    glfwSetFramebufferSizeCallback(window, framebuffer_size_callback);
//    //glad initialize
//    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress))
//    {
//        std::cout << "Failed to initialize GLAD" << std::endl;
//        return -1;
//    }

//    string workPath(current_path);
//    //scene initialized
    
//    scene = Scene(SCR_WIDTH, SCR_HEIGHT);
//    Cube cube;
//    Curve curve;
//    Triangle triangle(workPath+"/model/bunny.obj");

//    Mesh mesh(workPath+"/model/bunny.obj");

//    scene.AddObject(&cube);
//    scene.AddObject(&curve);
//    Shader cube_shader(workPath+"/shader/cube_vertex.shader", workPath+"/shader/cube_fragment.shader");
//    Shader curve_shader(workPath+"/shader/curve_vertex.shader", workPath+"/shader/curve_fragment.shader");
//    Shader triangle_shader(workPath+"/shader/triangle_vertex.shader", workPath+"/shader/triangle_fragment.shader");

//    GLuint curveShaderProgram = curve_shader.LoadShaders();
//    GLuint cubeShaderProgram = cube_shader.LoadShaders();
//    GLuint triangleShaderProgram = triangle_shader.LoadShaders();
//    //Set MouseButtionCallback
//    glfwSetMouseButtonCallback(window,mouse_button_callback);

//    glPointSize(10.0);
//    glEnable(GL_DEPTH_TEST);
	
//    GLuint texture1 = cube_shader.LoadTexture(cubeShaderProgram, workPath+"/texture/crate_1.jpg");
	
//    while(!glfwWindowShouldClose(window)){
//        processInput(window);
//        glClearColor(0.0f,0.0f,0.0f,1.0f);
//        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
//        //use curve shader
//        glUseProgram(curveShaderProgram);
//        curve.draw(SingleParameterMode, Chordal, CubicSpline);

//        glUseProgram(triangleShaderProgram);
//        triangle.draw(window,triangleShaderProgram,"transform",SCR_WIDTH,SCR_HEIGHT, GL_LINE_LOOP);

//        //use cube shader
//        cube_shader.ActiveTexture(texture1);
//        glUseProgram(cubeShaderProgram);
//        cube.draw(window, cubeShaderProgram, "transform", SCR_WIDTH, SCR_HEIGHT);

//        glfwSwapBuffers(window);
//        glfwPollEvents();
//    }
//    glfwTerminate();
    return a.exec();
}
