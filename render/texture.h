#ifndef TEXTURE_H
#define TEXTURE_H

#include <QOpenGLFunctions>
#include <eigen3/Eigen/Eigen>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <unordered_map>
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
                                                  {GL_TEXTURE_WRAP_T, GL_REPEAT},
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
                         {GL_TEXTURE_WRAP_T, GL_REPEAT},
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

/*class Texture {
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
};*/

class VirtualTexture {
public:
    static VirtualTexture &instance() {
        static VirtualTexture vt;
        return vt;
    }
    void increaseTextureRef(GLuint texture_id);
    void decreaseTextureRef(GLuint texture_id);
    void deallocateAllTexture();
    ~VirtualTexture();

private:
    void deallocateTexture(GLuint texture_id);
    std::unordered_map<GLuint, int> texture_page_table;
};

template <int DIM = 2> class Texture {
public:
    Texture() : valid(false) {
        if constexpr (DIM == 1) {
            param_list = {{GL_TEXTURE_WRAP_S, GL_REPEAT},
                          {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                          {GL_TEXTURE_MAG_FILTER, GL_LINEAR}};
            texture_target = GL_TEXTURE_1D;
            create_texture = [this](GLsizei size[DIM], void *texture_data) {
                glGenTextures(1, &texture_id);
                glBindTexture(texture_target, texture_id);

                for (auto &param : param_list) {
                    glTexParameteri(texture_target, param.parameter_name, param.parameter);
                }

                glTexImage1D(texture_target, 0, data_format, size[0], 0, data_format, data_type, texture_data);
                glGenerateMipmap(texture_target);
                // restore texture status
                glBindTexture(texture_target, 0);
            };
        } else if constexpr (DIM == 2) {
            param_list = {{GL_TEXTURE_WRAP_S, GL_REPEAT},
                          {GL_TEXTURE_WRAP_T, GL_REPEAT},
                          {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                          {GL_TEXTURE_MAG_FILTER, GL_LINEAR}};
            texture_target = GL_TEXTURE_2D;
            create_texture = [this](GLsizei size[DIM], void *texture_data) {
                glGenTextures(1, &texture_id);
                glBindTexture(texture_target, texture_id);

                for (auto &param : param_list) {
                    glTexParameteri(texture_target, param.parameter_name, param.parameter);
                }

                glTexImage2D(texture_target, 0, data_format, size[0], size[1], 0, data_format, data_type, texture_data);
                glGenerateMipmap(texture_target);
                // restore texture status
                glBindTexture(texture_target, 0);
            };
        } else if constexpr (DIM == 3) {
            param_list = {{GL_TEXTURE_WRAP_S, GL_REPEAT},
                          {GL_TEXTURE_WRAP_T, GL_REPEAT},
                          {GL_TEXTURE_WRAP_R, GL_REPEAT},
                          {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                          {GL_TEXTURE_MAG_FILTER, GL_LINEAR}};
            texture_target = GL_TEXTURE_3D;
            create_texture = [this](GLsizei size[DIM], void *texture_data) {
                glGenTextures(1, &texture_id);
                glBindTexture(texture_target, texture_id);

                for (auto &param : param_list) {
                    glTexParameteri(texture_target, param.parameter_name, param.parameter);
                }

                glTexImage2D(texture_target, 0, data_format, size[0], size[1], size[2], 0, data_format, data_type,
                             texture_data);
                glGenerateMipmap(texture_target);
                // restore texture status
                glBindTexture(texture_target, 0);
            };
        }
    }
    Texture(const Texture &texture) {
        releaseTexture();
        valid = texture.valid;
        texture_id = texture.texture_id;
        texture_target = texture.texture_target;
        create_texture = texture.create_texture;
        param_list = texture.param_list;
        data_format = texture.data_format;
        data_type = texture.data_type;
        if (valid)
            VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    Texture &operator=(const Texture &texture) {
        releaseTexture();
        valid = texture.valid;
        texture_id = texture.texture_id;
        texture_target = texture.texture_target;
        create_texture = texture.create_texture;
        param_list = texture.param_list;
        data_format = texture.data_format;
        data_type = texture.data_type;
        if (valid)
            VirtualTexture::instance().increaseTextureRef(texture_id);
        return *this;
    }
    void createTexture(const Eigen::Vector3f &color) {
        uint8_t single_color[4] = {static_cast<uint8_t>(color.x() * 255), static_cast<uint8_t>(color.y() * 255),
                                   static_cast<uint8_t>(color.z() * 255), 255};

        cv::Mat img = cv::Mat(1, 1, CV_8U, single_color);
        GLsizei size[DIM] = {1, 1};
        data_format = GL_RGB;
        data_type = GL_UNSIGNED_BYTE;
        releaseTexture();
        create_texture(size, img.data);
        valid = true;
        VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(const std::string &texture_path, GLenum format, GLenum type) {
        cv::Mat img = imread(texture_path, cv::IMREAD_COLOR);
        cv::cvtColor(img, img, cv::COLOR_BGR2RGB);
        GLsizei width = img.cols;
        GLsizei height = img.rows;
        GLsizei size[DIM] = {width, height};
        for (int i = 0; i < height / 2; ++i) {
            cv::Mat tmp = img.row(i).clone();
            img.row(i) = img.row(height - 1 - i) + 0;
            img.row(height - 1 - i) = tmp + 0;
        }
        data_format = format;
        data_type = type;
        releaseTexture();
        create_texture(size, img.data);
        valid = true;
        VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(uint8_t *data, size_t data_bytes, GLenum format, GLenum type) {
        std::vector<uint8_t> img_data(data, data + data_bytes);
        cv::Mat img = cv::imdecode(cv::Mat(img_data), cv::IMREAD_COLOR);
        cvtColor(img, img, cv::COLOR_BGR2RGB);
        GLsizei width = img.cols;
        GLsizei height = img.rows;
        GLsizei size[DIM] = {width, height};
        data_format = format;
        data_type = type;
        releaseTexture();
        create_texture(size, img.data);
        valid = true;
        VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(const std::string &texture_path, GLenum format, GLenum type,
                       std::vector<GLTextureParameter> &params) {
        param_list = params;
        createTexture(texture_path, format, type);
    }
    void createTexture(uint8_t *data, size_t data_bytes, GLenum format, GLenum type,
                       std::vector<GLTextureParameter> &params) {
        param_list = params;
        createTexture(data, data_bytes, format, type);
    }
    void bindTexture(GLenum sampler_targe) {
        if (valid) {
            // printf("bind texture id %d\n", texture_id);
            glActiveTexture(sampler_targe);
            glBindTexture(texture_target, texture_id);
        }
    }
    static void bindTexture(GLenum target, GLenum targeType, GLuint textureId) {
        glActiveTexture(target);
        glBindTexture(targeType, textureId);
    }
    void releaseTexture() {
        if (valid) {
            VirtualTexture::instance().decreaseTextureRef(texture_id);
            valid = false;
        }
    }
    virtual ~Texture() {
        if (valid)
            printf("dereference texture id %d\n", texture_id);
        releaseTexture();
    }

    // protected:
    bool valid;
    GLuint texture_id;
    GLenum texture_target;
    std::vector<GLTextureParameter> param_list;

private:
    std::function<void(GLsizei[DIM], void *)> create_texture;
    GLenum data_format;
    GLenum data_type;
};

using Texture1D = Texture<1>;
using Texture2D = Texture<2>;
using Texture3D = Texture<3>;

class TextureCubeMap : public Texture2D {
public:
    TextureCubeMap();
    TextureCubeMap(const TextureCubeMap &texture) {
        releaseTexture();
        valid = texture.valid;
        texture_id = texture.texture_id;
        texture_target = texture.texture_target;
        create_texture = texture.create_texture;
        param_list = texture.param_list;
        std::memmove(data_format, texture.data_format, sizeof(data_format));
        std::memmove(data_type, texture.data_type, sizeof(data_type));
        if (valid)
            VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    TextureCubeMap &operator=(const TextureCubeMap &texture) {
        releaseTexture();
        valid = texture.valid;
        texture_id = texture.texture_id;
        texture_target = texture.texture_target;
        create_texture = texture.create_texture;
        param_list = texture.param_list;
        std::memmove(data_format, texture.data_format, sizeof(data_format));
        std::memmove(data_type, texture.data_type, sizeof(data_type));
        if (valid)
            VirtualTexture::instance().increaseTextureRef(texture_id);
        return *this;
    }
    void createTexture(const std::vector<std::string> &cube_map);
    void loadCubeMapPixels(const std::vector<std::string> &cube_map, std::pair<int, int> &wh,
                           std::vector<Eigen::Vector3f> &pixels);

private:
    std::function<void(const std::vector<std::string> &)> create_texture;
    GLenum data_format[6];
    GLenum data_type[6];
};

} // namespace Vernon

#endif
