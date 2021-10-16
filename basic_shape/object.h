#ifndef OBJECT_HEADER
#define OBJECT_HEADER

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <eigen3/Eigen/Eigen>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

class Object{
public:
    virtual void MouseCallback(GLFWwindow *window, int button, int action, int mods, std::pair<double,double> &curPos,std::pair<double,double> &prevPos) = 0;
};

#endif