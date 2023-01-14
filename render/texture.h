#ifndef TEXTURE_H
#define TEXTURE_H

#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <eigen3/Eigen/Eigen>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

namespace Vernon {


enum ImageType { IMAGE_RAW, IMAGE_JPEG, IMAGE_PNG };
enum TextureType { COLOR_TEXTURE, NORMAL_TEXTURE};

struct TextureEntry {
    TextureEntry() { tex_id = 0xffffffff; }
    TextureEntry(const std::string &path, TextureType type);
    TextureEntry(const TextureEntry &te);
    TextureEntry &operator=(const TextureEntry &te);
    Eigen::Vector3f samplePixel(int i, int j);
    void loadTexture(const std::string &path, TextureType type);
    void generateTexture(GLint param = GL_CLAMP_TO_BORDER);
    void bindTexture(GLenum target, GLenum targeType);
    void releaseTexture();
    ~TextureEntry() { releaseTexture(); }
    TextureType tex_type;
    GLuint tex_id;
    cv::Mat img;
    std::string tex_path;
};

class Texture {
public:
    Texture();
    GLuint loadTexture(const std::string &name);
    GLuint loadTexture(std::string &name,
                       std::vector<std::pair<GLenum, GLuint>> &texParam);
    GLuint loadTexture(uint8_t *image_data, size_t bytes_size, ImageType type);
    GLuint loadTexture(uint8_t *image_data, size_t bytes_size, ImageType type,
                       std::vector<std::pair<GLenum, GLuint>> &texParam);
    GLuint createTexture(Eigen::Vector3f &color);
    GLuint loadCubeMapTexture(std::vector<std::string> &cube_map);
    void bindTexture(GLenum target, GLenum targeType, GLuint textureId);
    void loadCubeMapPixels(std::vector<std::string> &cube_map,
                           std::vector<Eigen::Vector3f> &pixels);
    std::pair<int, int> getCubeMapWH(std::vector<std::string> &cube_map);
};

class VirtualTexture {

};

}

#endif
