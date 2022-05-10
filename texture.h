#ifndef TEXTURE_H
#define TEXTURE_H

#include <vector>
#include <string>
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <opencv2/opencv.hpp>

class Texture {
public:
	Texture();
    GLuint loadTexture(std::string &name);
    GLuint loadCubeMapTexture(std::vector<std::string> &cube_map);
	void bindTexture();
};



#endif
