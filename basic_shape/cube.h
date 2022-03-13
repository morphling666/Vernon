#include "object.h"

class Cube : public Object {
public:
    Cube() {
        offset_X = 0.0;
        offset_Y = 0.0;
        angleX = 0.0f;
        angleY = 0.0f;
    }
    void draw(GLFWwindow *window, GLuint programID, const char *shader_var,
              int screenWidth, int screenHeight);
    void MouseCallback(GLFWwindow *window, int button, int action, int mods,
                       std::pair<double, double> &curPos,
                       std::pair<double, double> &prevPos);
    void KeyboardResponse();

private:
    glm::mat4 getTransformMatrix(GLFWwindow *window, int screenWidth,
                                 int screenHeight);
    GLfloat vertices[120] = {
        // front
        -0.5f,
        -0.5f,
        -0.5f,
        0.0f,
        0.0f,
        0.5f,
        -0.5f,
        -0.5f,
        1.0f,
        0.0f,
        0.5f,
        0.5f,
        -0.5f,
        1.0f,
        1.0f,
        -0.5f,
        0.5f,
        -0.5f,
        0.0f,
        1.0f,
        // behind
        -0.5f,
        -0.5f,
        0.5f,
        0.0f,
        0.0f,
        0.5f,
        -0.5f,
        0.5f,
        1.0f,
        0.0f,
        0.5f,
        0.5f,
        0.5f,
        1.0f,
        1.0f,
        -0.5f,
        0.5f,
        0.5f,
        0.0f,
        1.0f,
        // left
        -0.5f,
        0.5f,
        0.5f,
        1.0f,
        0.0f,
        -0.5f,
        0.5f,
        -0.5f,
        1.0f,
        1.0f,
        -0.5f,
        -0.5f,
        -0.5f,
        0.0f,
        1.0f,
        -0.5f,
        -0.5f,
        0.5f,
        0.0f,
        0.0f,
        // right
        0.5f,
        0.5f,
        0.5f,
        1.0f,
        0.0f,
        0.5f,
        0.5f,
        -0.5f,
        1.0f,
        1.0f,
        0.5f,
        -0.5f,
        -0.5f,
        0.0f,
        1.0f,
        0.5f,
        -0.5f,
        0.5f,
        0.0f,
        0.0f,
        // bottom
        -0.5f,
        -0.5f,
        -0.5f,
        0.0f,
        1.0f,
        0.5f,
        -0.5f,
        -0.5f,
        1.0f,
        1.0f,
        0.5f,
        -0.5f,
        0.5f,
        1.0f,
        0.0f,
        -0.5f,
        -0.5f,
        0.5f,
        0.0f,
        0.0f,
        // top
        -0.5f,
        0.5f,
        -0.5f,
        0.0f,
        1.0f,
        0.5f,
        0.5f,
        -0.5f,
        1.0f,
        1.0f,
        0.5f,
        0.5f,
        0.5f,
        1.0f,
        0.0f,
        -0.5f,
        0.5f,
        0.5f,
        0.0f,
        0.0f,
    };
    unsigned indices[6] = {
        0, 1, 2, 2, 3, 0,
    };
    unsigned int VAO;
    unsigned int VBO;
    unsigned int EBO;
    double offset_X;
    double offset_Y;
    float angleX;
    float angleY;
};
