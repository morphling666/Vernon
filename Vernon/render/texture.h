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
    GLenum parameter_name;
    GLint parameter;
};

template <int DIM> struct GLTexImage {
    GLint level = 0;
    GLint internalformat = GL_RGBA;
    std::array<GLsizei, DIM> size;
    GLint border = 0;
    GLenum format = GL_RGB;
    GLenum type = GL_UNSIGNED_BYTE;
};

using GLTexImage1D = GLTexImage<1>;
using GLTexImage2D = GLTexImage<2>;
using GLTexImage3D = GLTexImage<3>;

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
    Texture() : _valid(false) {
        if constexpr (DIM == 1) {
            param_list = {{GL_TEXTURE_WRAP_S, GL_REPEAT},
                          {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                          {GL_TEXTURE_MAG_FILTER, GL_LINEAR}};
#if defined(VERNON_OPENGL_ES3)
            texture_target = GL_TEXTURE_2D;
#else
            texture_target = GL_TEXTURE_1D;
#endif
            create_texture = [this](const std::array<GLsizei, DIM> &size, void *texture_data) {
                VernonOpenGLBackend.glGenTextures(1, &texture_id);
                VernonOpenGLBackend.glBindTexture(texture_target, texture_id);

                for (auto &param : param_list) {
                    VernonOpenGLBackend.glTexParameteri(texture_target, param.parameter_name, param.parameter);
                }

                VernonOpenGLBackend.glTexImage1D(texture_target, tex_image.level, tex_image.internalformat,
                                                 tex_image.size[0], tex_image.border, tex_image.format, tex_image.type,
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
            create_texture = [this](void *texture_data) {
                VernonOpenGLBackend.glGenTextures(1, &texture_id);
                VernonOpenGLBackend.glBindTexture(texture_target, texture_id);

                for (auto &param : param_list) {
                    VernonOpenGLBackend.glTexParameteri(texture_target, param.parameter_name, param.parameter);
                }

                VernonOpenGLBackend.glTexImage2D(texture_target, tex_image.level, tex_image.internalformat,
                                                 tex_image.size[0], tex_image.size[1], tex_image.border,
                                                 tex_image.format, tex_image.type, texture_data);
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
            create_texture = [this](void *texture_data) {
                VernonOpenGLBackend.glGenTextures(1, &texture_id);
                VernonOpenGLBackend.glBindTexture(texture_target, texture_id);

                for (auto &param : param_list) {
                    VernonOpenGLBackend.glTexParameteri(texture_target, param.parameter_name, param.parameter);
                }

                VernonOpenGLBackend.glTexImage3D(texture_target, tex_image.level, tex_image.internalformat,
                                                 tex_image.size[0], tex_image.size[1], tex_image.size[2],
                                                 tex_image.border, tex_image.format, tex_image.type, texture_data);
                VernonOpenGLBackend.glGenerateMipmap(texture_target);
                // restore texture status
                VernonOpenGLBackend.glBindTexture(texture_target, 0);
            };
        }
    }
    Texture(const Texture &texture) : _valid(false) { *this = texture; }
    Texture &operator=(const Texture &texture) {
        if (this == &texture) {
            // if the same object
            return *this;
        }
        releaseTexture();
        _valid = texture._valid;
        texture_id = texture.texture_id;
        texture_target = texture.texture_target;
        create_texture = texture.create_texture;
        param_list = texture.param_list;
        tex_image = texture.tex_image;
        if (_valid)
            VirtualTexture::instance().increaseTextureRef(texture_id);
        return *this;
    }
    void createTexture(const GLTexImage<DIM> &tex_img) { createTexture(tex_img, param_list); }
    void createTexture(const GLTexImage<DIM> &tex_img, const std::vector<GLTextureParameter> &params,
                       void *data = nullptr) {
        tex_image = tex_img;
        param_list = params;
        releaseTexture();
        create_texture(data);
        _valid = true;
        VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(const Eigen::Vector3f &color) {
        uint8_t single_color[4] = {static_cast<uint8_t>(color.x() * 255), static_cast<uint8_t>(color.y() * 255),
                                   static_cast<uint8_t>(color.z() * 255), 255};

        cv::Mat img = cv::Mat(1, 1, CV_8U, single_color);
        tex_image.size = {1, 1};
        releaseTexture();
        create_texture(img.data);
        _valid = true;
        VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(const std::string &texture_path, bool flip = false) {
        cv::Mat img = imread(texture_path, cv::IMREAD_UNCHANGED);
        if (img.channels() == 1) {
            tex_image.format = GL_RED;
        } else if (img.channels() == 2) {
            tex_image.format = GL_RG;
        } else if (img.channels() == 3) {
            tex_image.format = GL_BGR;
        } else if (img.channels() == 4) {
            tex_image.format = GL_BGRA;
        }
        if (flip)
            cv::flip(img, img, 0);
        tex_image.size = {img.cols, img.rows};
        releaseTexture();
        create_texture(img.data);
        _valid = true;
        VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(uint8_t *data, size_t data_bytes, bool flip = false) {
        std::vector<uint8_t> img_data(data, data + data_bytes);
        cv::Mat img = cv::imdecode(cv::Mat(img_data), cv::IMREAD_UNCHANGED);
        if (img.channels() == 1) {
            tex_image.format = GL_RED;
        } else if (img.channels() == 2) {
            tex_image.format = GL_RG;
        } else if (img.channels() == 3) {
            tex_image.format = GL_BGR;
        } else if (img.channels() == 4) {
            tex_image.format = GL_BGRA;
        }
        if (flip)
            cv::flip(img, img, 0);
        // cvtColor(img, img, cv::COLOR_BGR2RGB);
        // tex_image.format = format;
        tex_image.size = {img.cols, img.rows};
        releaseTexture();
        create_texture(img.data);
        _valid = true;
        VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(const cv::Mat &img) {
        GLenum format;
        if (img.channels() == 3) {
            format = GL_BGR;
        } else if (img.channels() == 4) {
            format = GL_BGRA;
        }
        tex_image.size = {img.cols, img.rows};
        tex_image.format = format;
        releaseTexture();
        create_texture(img.data);
        _valid = true;
        VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(const std::string &texture_path, std::vector<GLTextureParameter> &params, bool flip = false) {
        param_list = params;
        createTexture(texture_path, flip);
    }
    void createTexture(uint8_t *data, size_t data_bytes, std::vector<GLTextureParameter> &params, bool flip = false) {
        param_list = params;
        createTexture(data, data_bytes, flip);
    }
    void bindTexture(GLenum sampler_targe) const {
        if (_valid) {
            // printf("bind texture id %d\n", texture_id);
            VernonOpenGLBackend.glActiveTexture(sampler_targe);
            VernonOpenGLBackend.glBindTexture(texture_target, texture_id);
        }
    }
    static void bindTexture(GLenum target, GLenum targeType, GLuint textureId) {
        VernonOpenGLBackend.glActiveTexture(target);
        VernonOpenGLBackend.glBindTexture(targeType, textureId);
    }
    static void releaseResource(GLuint texture_id) { VernonOpenGLBackend.glDeleteTextures(1, &texture_id); }
    void releaseTexture() {
        if (_valid) {
            VirtualTexture::instance().decreaseTextureRef(texture_id);
            _valid = false;
        }
    }
    bool valid() const { return _valid; }
    GLuint textureId() const { return texture_id; }
    const GLTexImage<DIM> &texImage() const { return tex_image; }
    const std::vector<GLTextureParameter> &texParameters() const { return param_list; }
    virtual ~Texture() { releaseTexture(); }

protected:
    bool _valid;
    GLuint texture_id;
    GLenum texture_target;
    std::vector<GLTextureParameter> param_list;

private:
    std::function<void(void *)> create_texture;
    GLTexImage<DIM> tex_image;
    // GLenum data_format;
    // GLenum data_type;
};

using Texture1D = Texture<1>;
using Texture2D = Texture<2>;
using Texture3D = Texture<3>;

class TextureCubeMap : public Texture2D {
public:
    TextureCubeMap();
    TextureCubeMap(const TextureCubeMap &texture) {
        _valid = false;
        *this = texture;
    }
    TextureCubeMap &operator=(const TextureCubeMap &texture) {
        releaseTexture();
        _valid = texture._valid;
        texture_id = texture.texture_id;
        texture_target = texture.texture_target;
        create_texture = texture.create_texture;
        param_list = texture.param_list;
        data_format = texture.data_format;
        data_type = texture.data_type;
        if (_valid)
            VirtualTexture::instance().increaseTextureRef(texture_id);
        return *this;
    }
    void createTexture(const std::array<std::string, 6> &cube_map);
    void loadCubeMapPixels(const std::array<std::string, 6> &cube_map, std::pair<int, int> &wh,
                           std::vector<Eigen::Vector3f> &pixels);

private:
    std::function<void(const std::array<std::string, 6> &)> create_texture;
    std::array<GLenum, 6> data_format;
    std::array<GLenum, 6> data_type;
};

} // namespace Render
} // namespace Vernon

#endif
