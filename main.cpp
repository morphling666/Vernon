#include "mainwindow.h"

#include <QApplication>
#include "Shader.h"
#include "basic_shape/cube.h"
#include "basic_shape/curve.h"
#include "Scene.h"
#include <iostream>
using namespace std;

const unsigned int SCR_WIDTH =700;
const unsigned int SCR_HEIGHT = 600;

Scene scene;

void framebuffer_size_callback(GLFWwindow *window,int width,int height){
    glViewport(0,0,width,height);
}
void processInput(GLFWwindow *window){
    if(glfwGetKey(window,GLFW_KEY_ESCAPE) == GLFW_PRESS){
        glfwSetWindowShouldClose(window, true);
    }
}

void mouse_button_callback(GLFWwindow *window, int button, int action, int mods){
	scene.SceneButtonCallback(window, button, action, mods);
}
int main(int argc, char *argv[])
{
    QApplication a(argc, argv);
    MainWindow w;
    w.show();
	
	if(!glfwInit()){
		cerr<<"glfw init fail!"<<endl;
		return -1;
	}
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#endif
    //Create window
    GLFWwindow *window = glfwCreateWindow(SCR_WIDTH, SCR_HEIGHT, "Canvas", NULL, NULL);
    if(window == NULL){
        std::cout << "Failed to create window" << std::endl;
        glfwTerminate();
        return -1;
    }
    glfwMakeContextCurrent(window);
    glfwSetFramebufferSizeCallback(window, framebuffer_size_callback);
    //glad initialize
    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress))
    {
        std::cout << "Failed to initialize GLAD" << std::endl;
        return -1;
    }

    //scene initialized
	scene = Scene(SCR_WIDTH, SCR_HEIGHT);
	Cube cube;
	Curve curve;

	scene.AddObject(&cube);
	scene.AddObject(&curve);

	Shader cube_shader("/Users/yuanxinyu/3DCreator/shader/cube_vertex.shader", "/Users/yuanxinyu/3DCreator/shader/cube_fragment.shader");
	Shader curve_shader("/Users/yuanxinyu/3DCreator/shader/curve_vertex.shader", "/Users/yuanxinyu/3DCreator/shader/curve_fragment.shader");

	GLuint curveShaderProgram = curve_shader.LoadShaders();
	GLuint cubeShaderProgram = cube_shader.LoadShaders();
    
	//Set MouseButtionCallback
	glfwSetMouseButtonCallback(window,mouse_button_callback);

	glPointSize(10.0);
	glEnable(GL_DEPTH_TEST);
	
	GLuint texture1 = cube_shader.LoadTexture(cubeShaderProgram, "/Users/yuanxinyu/3DCreator/texture/crate_1.jpg");
	
    while(!glfwWindowShouldClose(window)){
        processInput(window);
        glClearColor(0.0f,0.0f,0.0f,1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
		//use curve shader
        glUseProgram(curveShaderProgram);
		curve.draw(RidgeRegressionMode);

		//use cube shader
		cube_shader.ActiveTexture(texture1);
		glUseProgram(cubeShaderProgram);
		cube.draw(window, cubeShaderProgram, "transform", SCR_WIDTH, SCR_HEIGHT);

        glfwSwapBuffers(window);
        glfwPollEvents();
    }
    glfwTerminate();	
    return a.exec();
}
