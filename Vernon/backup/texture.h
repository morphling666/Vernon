#ifndef TEXTURE_H
#define TEXTURE_H

#include "backends/OpenGL/opengl_impl.h"
#include <eigen3/Eigen/Eigen>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace Vernon {
namespace Render {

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

class SharedResource {
public:
    SharedResource(): counter(NULL) {}
    virtual ~SharedResource() {}
    bool valid() const {
        return counter != NULL;
    }
protected:
    virtual void releaseResource() = 0;
    void increaseReference() {
        if (counter)
            *counter += 1;
        else {
            counter = new uint32_t(1);
        }
    }
    void decreaseReference() {
        if (counter) {
            *counter -=1;
            std::cout<<"count="<<*counter<<std::endl;
            if (!(*counter)) {
                releaseResource();
                std::cout<<"valid, destroy"<<std::endl;
                delete counter;
            }
        } else {
            std::cout<<"not valid, destroy"<<std::endl;
        }
    }
    uint32_t *counter;
};

template <int DIM = 2> class Texture: public SharedResource {
public:
    Texture() : SharedResource() {
        if constexpr (DIM == 1) {
            param_list = {{GL_TEXTURE_WRAP_S, GL_REPEAT},
                          {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                          {GL_TEXTURE_MAG_FILTER, GL_LINEAR}};
#if defined(VERNON_OPENGL_ES3)
            texture_target = GL_TEXTURE_2D;
#else
            texture_target = GL_TEXTURE_1D;
#endif
            create_texture = [this](GLsizei size[DIM], void *texture_data) {
                VernonOpenGLBackend.glGenTextures(1, &texture_id);
                VernonOpenGLBackend.glBindTexture(texture_target, texture_id);

                for (auto &param : param_list) {
                    VernonOpenGLBackend.glTexParameteri(texture_target, param.parameter_name, param.parameter);
                }

                VernonOpenGLBackend.glTexImage1D(texture_target, 0, data_format, size[0], 0, data_format, data_type,
                                                 texture_data);
                VernonOpenGLBackend.glGenerateMipmap(texture_target);
                // restore texture status
                VernonOpenGLBackend.glBindTexture(texture_target, 0);
            };
        } else if constexpr (DIM == 2) {
            param_list = {{GL_TEXTURE_WRAP_S, GL_REPEAT},
                          {GL_TEXTURE_WRAP_T, GL_REPEAT},
                          {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                          {GL_TEXTURE_MAG_FILTER, GL_LINEAR}};
            texture_target = GL_TEXTURE_2D;
            create_texture = [this](GLsizei size[DIM], void *texture_data) {
                VernonOpenGLBackend.glGenTextures(1, &texture_id);
                VernonOpenGLBackend.glBindTexture(texture_target, texture_id);

                for (auto &param : param_list) {
                    VernonOpenGLBackend.glTexParameteri(texture_target, param.parameter_name, param.parameter);
                }

                VernonOpenGLBackend.glTexImage2D(texture_target, 0, GL_RGBA, size[0], size[1], 0, data_format,
                                                 data_type, texture_data);
                VernonOpenGLBackend.glGenerateMipmap(texture_target);
                // restore texture status
                VernonOpenGLBackend.glBindTexture(texture_target, 0);
            };
        } else if constexpr (DIM == 3) {
            param_list = {{GL_TEXTURE_WRAP_S, GL_REPEAT},
                          {GL_TEXTURE_WRAP_T, GL_REPEAT},
                          {GL_TEXTURE_WRAP_R, GL_REPEAT},
                          {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                          {GL_TEXTURE_MAG_FILTER, GL_LINEAR}};
            texture_target = GL_TEXTURE_3D;
            create_texture = [this](GLsizei size[DIM], void *texture_data) {
                VernonOpenGLBackend.glGenTextures(1, &texture_id);
                VernonOpenGLBackend.glBindTexture(texture_target, texture_id);

                for (auto &param : param_list) {
                    VernonOpenGLBackend.glTexParameteri(texture_target, param.parameter_name, param.parameter);
                }

                VernonOpenGLBackend.glTexImage3D(texture_target, 0, data_format, size[0], size[1], size[2], 0,
                                                 data_format, data_type, texture_data);
                VernonOpenGLBackend.glGenerateMipmap(texture_target);
                // restore texture status
                VernonOpenGLBackend.glBindTexture(texture_target, 0);
            };
        }
    }
    Texture(const Texture &texture) {
        *this = texture;
    }
    Texture &operator=(const Texture &texture) {
        decreaseReference();
        counter = texture.counter;
        texture_id = texture.texture_id;
        texture_target = texture.texture_target;
        create_texture = texture.create_texture;
        param_list = texture.param_list;
        data_format = texture.data_format;
        data_type = texture.data_type;
        if (valid())
            increaseReference();
        return *this;
    }
    void createTexture(GLsizei texture_size[DIM]) {
        data_format = GL_RGB;
        data_type = GL_UNSIGNED_BYTE;
        decreaseReference();
        create_texture(texture_size, NULL);
        increaseReference();
        // VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(const Eigen::Vector3f &color) {
        uint8_t single_color[4] = {static_cast<uint8_t>(color.x() * 255), static_cast<uint8_t>(color.y() * 255),
                                   static_cast<uint8_t>(color.z() * 255), 255};

        cv::Mat img = cv::Mat(1, 1, CV_8U, single_color);
        GLsizei size[DIM] = {1, 1};
        data_format = GL_RGB;
        data_type = GL_UNSIGNED_BYTE;
        decreaseReference();
        create_texture(size, img.data);
        increaseReference();
        // VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(const std::string &texture_path, GLenum format, GLenum type) {
        cv::Mat img = imread(texture_path, cv::IMREAD_UNCHANGED);
        if (img.channels() == 3) {
            format = GL_BGR;
        } else if (img.channels() == 4) {
            format = GL_BGRA;
        }
        // cv::cvtColor(img, img, cv::COLOR_BGRA2RGBA);
        GLsizei width = img.cols;
        GLsizei height = img.rows;
        GLsizei size[DIM] = {width, height};
        // for (int i = 0; i < height / 2; ++i) {
        //     cv::Mat tmp = img.row(i).clone();
        //     img.row(i) = img.row(height - 1 - i) + 0;
        //     img.row(height - 1 - i) = tmp + 0;
        // }
        data_format = format;
        data_type = type;
        decreaseReference();
        create_texture(size, img.data);
        increaseReference();
        // VirtualTexture::instance().increaseTextureRef(texture_id);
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
        decreaseReference();
        create_texture(size, img.data);
        increaseReference();
        // VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(const cv::Mat &img) {
        GLenum format;
        if (img.channels() == 3) {
            format = GL_BGR;
        } else if (img.channels() == 4) {
            format = GL_BGRA;
        }
        GLsizei width = img.cols;
        GLsizei height = img.rows;
        GLsizei size[DIM] = {width, height};
        data_format = format;
        data_type = GL_UNSIGNED_BYTE;
        decreaseReference();
        create_texture(size, img.data);
        increaseReference();
        // VirtualTexture::instance().increaseTextureRef(texture_id);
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
        if (valid()) {
            // printf("bind texture id %d\n", texture_id);
            VernonOpenGLBackend.glActiveTexture(sampler_targe);
            VernonOpenGLBackend.glBindTexture(texture_target, texture_id);
        }
    }
    static void bindTexture(GLenum target, GLenum targeType, GLuint textureId) {
        VernonOpenGLBackend.glActiveTexture(target);
        VernonOpenGLBackend.glBindTexture(targeType, textureId);
    }
    GLuint textureId() const { return texture_id; }
    virtual ~Texture() {
        decreaseReference();
    }
protected:
    void releaseResource() override {
        std::cout<<"delete texture="<<texture_id<<std::endl;
        VernonOpenGLBackend.glDeleteTextures(1, &texture_id);
    }
    // bool valid;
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
        *this = texture;
    }
    TextureCubeMap &operator=(const TextureCubeMap &texture) {
        decreaseReference();
        counter = texture.counter;
        texture_id = texture.texture_id;
        texture_target = texture.texture_target;
        create_texture = texture.create_texture;
        param_list = texture.param_list;
        std::memmove(data_format, texture.data_format, sizeof(data_format));
        std::memmove(data_type, texture.data_type, sizeof(data_type));
        increaseReference();
            //VirtualTexture::instance().increaseTextureRef(texture_id);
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

} // namespace Render
} // namespace Vernon

#endif
