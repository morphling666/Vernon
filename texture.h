#ifndef TEXTURE_H
#define TEXTURE_H

#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <eigen3/Eigen/Eigen>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

class Texture {
public:
    Texture();
    GLuint loadTexture(std::string &name);
    GLuint loadCubeMapTexture(std::vector<std::string> &cube_map);
    void bindTexture(GLenum target, GLenum targeType, GLuint textureId);
    void loadCubeMapPixels(std::vector<std::string> &cube_map,
                           std::vector<Eigen::Vector3f> &pixels);
    std::pair<int, int> getCubeMapWH(std::vector<std::string> &cube_map);
};

#endif
