#include "cube.h"
#include <iostream>
using namespace std;

void Cube::KeyboardResponse() {}
void Cube::MouseCallback(GLFWwindow *window, int button, int action, int mods,
                         std::pair<double, double> &curPos,
                         std::pair<double, double> &prevPos) {
    if (action == GLFW_PRESS) {
        switch (button) {
        case GLFW_MOUSE_BUTTON_LEFT:
            cout << "left click: x, y " << curPos.first << ", " << curPos.second
                 << endl;
            break;
        case GLFW_MOUSE_BUTTON_RIGHT:
            cout << "right click: x, y " << curPos.first << ", "
                 << curPos.second << endl;
            break;
        default:
            break;
        }
    } else if (action == GLFW_RELEASE) {
        switch (button) {
        case GLFW_MOUSE_BUTTON_RIGHT:
            cout << "release" << endl;
            offset_X = curPos.first - prevPos.first;
            offset_Y = curPos.second - prevPos.second;
            break;
        default:
            break;
        }
    }
}

void Cube::draw(GLFWwindow *window, GLuint programID, const char *shader_var,
                int screenWidth, int screenHeight) {
    glm::mat4 transform = getTransformMatrix(window, screenWidth, screenHeight);
    unsigned transformLoc = glGetUniformLocation(programID, "transform");
    glUniformMatrix4fv(transformLoc, 1, GL_FALSE, glm::value_ptr(transform));
    // unsigned int VBO,VAO,EBO;
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glGenBuffers(1, &EBO);
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(indices), indices,
                 GL_STATIC_DRAW);

    for (int i = 0; i < 6; ++i) {
        void *ptr = (void *)(vertices + 20 * i);
        size_t size = 20 * sizeof(GLfloat);
        glBufferData(GL_ARRAY_BUFFER, size, ptr, GL_STATIC_DRAW);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5 * sizeof(float),
                              (void *)0);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float),
                              (void *)(3 * sizeof(float)));
        glEnableVertexAttribArray(1);

        glBindVertexArray(VAO);
        glDrawElements(GL_POINTS, 6, GL_UNSIGNED_INT, 0);
        // glDrawElements(GL_LINE_STRIP,6,GL_UNSIGNED_INT,0);
        glDrawElements(GL_TRIANGLES, 6, GL_UNSIGNED_INT, 0);
    }
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    glDeleteBuffers(1, &EBO);
}

glm::mat4 Cube::getTransformMatrix(GLFWwindow *window, int screenWidth,
                                   int screenHeight) {
    glm::mat4 transform = glm::mat4(1.0f);
    glm::mat4 rotate = glm::mat4(1.0f);

    if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS) {
        angleY -= glm::radians(15.0f);
    } else if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS) {
        angleY += glm::radians(15.0f);
    } else if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS) {
        angleX -= glm::radians(15.0f);
    } else if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS) {
        angleX += glm::radians(15.0f);
    }
    if (abs(offset_X) > 0.01 || abs(offset_Y) > 0.01) {
        glm::mat4 move = glm::mat4(1.0f);
        rotate =
            rotate * glm::translate(move, glm::vec3(offset_X, offset_Y, 0.0f));
    }
    glm::mat4 projection = glm::mat4(1.0f);
    projection = glm::perspective(
        glm::radians(45.0f), (float)screenWidth / screenHeight, 0.1f, 100.0f);
    glm::mat4 view = glm::mat4(1.0f);
    view = glm::translate(view, glm::vec3(0.0f, 0.0f, -3.0f));
    rotate = glm::rotate(rotate, angleX, glm::vec3(1.0f, 0.0f, 0.0f));
    rotate = glm::rotate(rotate, angleY, glm::vec3(0.0f, 1.0f, 0.0f));
    transform = projection * view * rotate;
    return transform;
}