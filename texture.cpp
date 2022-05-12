#include "texture.h"
using namespace std;
using namespace cv;

Texture::Texture() {}

GLuint Texture::loadTexture(string &name) {
    Mat img = imread(name, IMREAD_COLOR);
    cvtColor(img, img, COLOR_BGR2RGB);
    GLsizei width = img.cols;
    GLsizei height = img.rows;
    for (int i = 0; i < height / 2; ++i) {
        Mat tmp = img.row(i).clone();
        img.row(i) = img.row(height - 1 - i) + 0;
        img.row(height - 1 - i) = tmp + 0;
    }
    GLuint textureId;
    glGenTextures(1, &textureId);
    glBindTexture(GL_TEXTURE_2D, textureId);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER,
                    GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB,
                 GL_UNSIGNED_BYTE, img.data);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
    return textureId;
}

GLuint Texture::loadCubeMapTexture(vector<string> &cube_map) {
    GLuint textureID;
    glGenTextures(1, &textureID);
    glBindTexture(GL_TEXTURE_CUBE_MAP, textureID);

    for (size_t i = 0; i < cube_map.size(); i++) {
        Mat img = imread(cube_map[i], IMREAD_COLOR);
        cvtColor(img, img, COLOR_BGR2RGB);
        GLsizei width = img.cols;
        GLsizei height = img.rows;
        //        for (int i = 0; i < height / 2; ++i) {
        //            Mat tmp = img.row(i).clone();
        //            img.row(i) = img.row(height - 1 - i) + 0;
        //            img.row(height - 1 - i) = tmp + 0;
        //        }
        glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, 0, GL_RGB, width,
                     height, 0, GL_RGB, GL_UNSIGNED_BYTE, img.data);
        glGenerateMipmap(GL_TEXTURE_CUBE_MAP);
    }
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);

    glBindTexture(GL_TEXTURE_2D, 0);

    return textureID;
}

void Texture::bindTexture(GLenum target, GLenum targeType, GLuint textureId) {
    glActiveTexture(target);
    glBindTexture(targeType, textureId);
}
