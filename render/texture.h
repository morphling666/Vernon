#ifndef TEXTURE_H
#define TEXTURE_H

#include <QOpenGLFunctions>
#include <eigen3/Eigen/Eigen>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

namespace Vernon {

enum ImageType { IMAGE_RAW, IMAGE_JPEG, IMAGE_PNG };

struct GLTextureParameter {
    GLTextureParameter() : parameter_name(GL_TEXTURE_WRAP_S), parameter(GL_REPEAT) {}
    GLTextureParameter(GLenum pname, GLint param) : parameter_name(pname), parameter(param) {}
    GLTextureParameter(const GLTextureParameter &param) {
        parameter_name = param.parameter_name;
        parameter = param.parameter;
    }
    GLTextureParameter &operator=(const GLTextureParameter &param) {
        parameter_name = param.parameter_name;
        parameter = param.parameter;
        return *this;
    }
    GLenum parameter_name;
    GLint parameter;
};

struct TextureEntry {
    TextureEntry(GLenum tex_target = GL_TEXTURE_2D) : texture_target(tex_target), valid(false) {}
    TextureEntry(const TextureEntry &te);
    TextureEntry &operator=(const TextureEntry &te);
    Eigen::Vector3f samplePixel(int i, int j);
    bool isValid() { return valid; }
    void loadTexture(const std::string &path, const std::initializer_list<GLTextureParameter> &plist = {
                                                  {GL_TEXTURE_WRAP_S, GL_REPEAT},
                                                  {GL_TEXTURE_WRAP_S, GL_REPEAT},
                                                  {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                                                  {GL_TEXTURE_MAG_FILTER, GL_LINEAR}});
    void loadTexture(const Eigen::Vector3f &color, const std::initializer_list<GLTextureParameter> &plist = {
                                                       {GL_TEXTURE_WRAP_S, GL_REPEAT},
                                                       {GL_TEXTURE_WRAP_S, GL_REPEAT},
                                                       {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                                                       {GL_TEXTURE_MAG_FILTER, GL_LINEAR}});
    void loadTexture(uint8_t *data, size_t data_bytes,
                     const std::initializer_list<GLTextureParameter> &plist = {
                         {GL_TEXTURE_WRAP_S, GL_REPEAT},
                         {GL_TEXTURE_WRAP_S, GL_REPEAT},
                         {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                         {GL_TEXTURE_MAG_FILTER, GL_LINEAR}});
    void loadTexture(const cv::Mat &content, const std::initializer_list<GLTextureParameter> &plist = {
                                                 {GL_TEXTURE_WRAP_S, GL_REPEAT},
                                                 {GL_TEXTURE_WRAP_S, GL_REPEAT},
                                                 {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                                                 {GL_TEXTURE_MAG_FILTER, GL_LINEAR}});
    void loadTexture(const std::string &path, const std::vector<GLTextureParameter> &plist);
    void loadTexture(const Eigen::Vector3f &color, const std::vector<GLTextureParameter> &plist);
    void loadTexture(uint8_t *data, size_t data_bytes, const std::vector<GLTextureParameter> &plist);
    void loadTexture(const cv::Mat &content, const std::vector<GLTextureParameter> &plist);

    void bindTexture(GLenum sampler_targe);
    void releaseTexture();
    ~TextureEntry();
    GLenum texture_target;
    GLuint texture_id;
    std::vector<GLTextureParameter> param_list;
    bool valid;
    cv::Mat texture_content;

private:
    template <typename Iterator> void _loadTexture(Iterator begin, Iterator end) {
        GLsizei width = texture_content.cols;
        GLsizei height = texture_content.rows;
        param_list.clear();
        releaseTexture();
        glGenTextures(1, &texture_id);
        glBindTexture(texture_target, texture_id);

        for (Iterator it = begin; it != end; ++it) {
            glTexParameteri(texture_target, it->parameter_name, it->parameter);
            param_list.emplace_back(*it);
        }

        glTexImage2D(texture_target, 0, GL_RGB, width, height, 0, GL_RGB, GL_UNSIGNED_BYTE, texture_content.data);
        glGenerateMipmap(texture_target);
        // restore texture status
        glBindTexture(texture_target, 0);
        valid = true;
    }
};

class Texture {
public:
    Texture();
    GLuint loadTexture(const std::string &name);
    GLuint loadTexture(std::string &name, std::vector<std::pair<GLenum, GLuint>> &texParam);
    GLuint loadTexture(uint8_t *image_data, size_t bytes_size, ImageType type);
    GLuint loadTexture(uint8_t *image_data, size_t bytes_size, ImageType type,
                       std::vector<std::pair<GLenum, GLuint>> &texParam);
    GLuint createTexture(Eigen::Vector3f &color);
    GLuint loadCubeMapTexture(const std::vector<std::string> &cube_map);
    void bindTexture(GLenum target, GLenum targeType, GLuint textureId);
    void loadCubeMapPixels(const std::vector<std::string> &cube_map, std::vector<Eigen::Vector3f> &pixels);
    std::pair<int, int> getCubeMapWH(const std::vector<std::string> &cube_map);
};

class VirtualTexture {};

} // namespace Vernon

#endif
