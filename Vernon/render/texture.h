#ifndef TEXTURE_H
#define TEXTURE_H

#include "backends/OpenGL/opengl_impl.h"
#include "utils/image.h"

#include <Eigen/Eigen>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon {
namespace render {

enum ImageType { IMAGE_RAW, IMAGE_JPEG, IMAGE_PNG };

struct GLTextureParameter {
    GLenum parameter_name;
    GLint parameter;
};

template <int DIM> struct GLTexImage {
    size_t channelNum() const {
        size_t channel_num = 1;
        // color number
        switch (format) {
        case GL_RED:
            channel_num = 1;
            break;
        case GL_RG:
            channel_num = 2;
            break;
        case GL_RGB:
            channel_num = 3;
            break;
        case GL_BGR:
            channel_num = 3;
            break;
        case GL_RGBA:
            channel_num = 4;
            break;
        case GL_BGRA:
            channel_num = 4;
            break;
        }
        return channel_num;
    }
    size_t elementBytes() const {
        // type
        size_t channel_bytes = 1;
        switch (type) {
        case GL_UNIFORM_TYPE:
            channel_bytes = 1;
            break;
        case GL_FLOAT:
            channel_bytes = 4;
            break;
        }
        return channel_bytes;
    }
    size_t imageBytes() const {
        size_t channel_num = channelNum();
        size_t elem_bytes = elementBytes();
        size_t total_bytes = channel_num * elem_bytes;
        for (int i = 0; i < DIM; ++i)
            total_bytes = size[i];
        return total_bytes;
    }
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

/// \brief Common base for all GPU texture types.
/// Manages texture_id lifetime (VirtualTexture ref-counting), texture_target, and bind.
class TextureTrait {
public:
    bool valid() const { return texture_id != 0; }
    GLuint textureId() const { return texture_id; }

    void bindTexture(GLenum texture_unit) const;
    void releaseTexture();

    virtual ~TextureTrait();

protected:
    TextureTrait() = default;
    TextureTrait(const TextureTrait &other);
    TextureTrait &operator=(const TextureTrait &other);
    TextureTrait(TextureTrait &&other) noexcept;
    TextureTrait &operator=(TextureTrait &&other) noexcept;

    GLuint texture_id{0};
    GLenum texture_target{0};
};

template <int DIM = 2> class Texture : public TextureTrait {
public:
    Texture() {
        if constexpr (DIM == 1) {
            param_list_ = {{GL_TEXTURE_WRAP_S, GL_REPEAT},
                           {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                           {GL_TEXTURE_MAG_FILTER, GL_LINEAR}};
#if defined(VERNON_OPENGL_ES3)
            texture_target = GL_TEXTURE_2D;
#else
            texture_target = GL_TEXTURE_1D;
#endif
            create_texture_ = [this](const std::array<GLsizei, DIM> &size, void *texture_data) {
                glGenTextures(1, &texture_id);
                glBindTexture(texture_target, texture_id);

                for (auto &param : param_list_) {
                    glTexParameteri(texture_target, param.parameter_name, param.parameter);
                }

                glTexImage1D(texture_target, tex_image_.level, tex_image_.internalformat, tex_image_.size[0],
                             tex_image_.border, tex_image_.format, tex_image_.type, texture_data);
                glGenerateMipmap(texture_target);
                // restore texture status
                glBindTexture(texture_target, 0);
            };
        } else if constexpr (DIM == 2) {
            param_list_ = {{GL_TEXTURE_WRAP_S, GL_REPEAT},
                           {GL_TEXTURE_WRAP_T, GL_REPEAT},
                           {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                           {GL_TEXTURE_MAG_FILTER, GL_LINEAR}};
            texture_target = GL_TEXTURE_2D;
            create_texture_ = [this](void *texture_data) {
                glGenTextures(1, &texture_id);
                glBindTexture(texture_target, texture_id);

                for (auto &param : param_list_) {
                    glTexParameteri(texture_target, param.parameter_name, param.parameter);
                }
                glPixelStorei(GL_UNPACK_ALIGNMENT, 1);

                glTexImage2D(texture_target, tex_image_.level, tex_image_.internalformat, tex_image_.size[0],
                             tex_image_.size[1], tex_image_.border, tex_image_.format, tex_image_.type, texture_data);
                glGenerateMipmap(texture_target);
                // restore texture status
                glBindTexture(texture_target, 0);
            };
        } else if constexpr (DIM == 3) {
            param_list_ = {{GL_TEXTURE_WRAP_S, GL_REPEAT},
                           {GL_TEXTURE_WRAP_T, GL_REPEAT},
                           {GL_TEXTURE_WRAP_R, GL_REPEAT},
                           {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                           {GL_TEXTURE_MAG_FILTER, GL_LINEAR}};
            texture_target = GL_TEXTURE_3D;
            create_texture_ = [this](void *texture_data) {
                glGenTextures(1, &texture_id);
                glBindTexture(texture_target, texture_id);

                for (auto &param : param_list_) {
                    glTexParameteri(texture_target, param.parameter_name, param.parameter);
                }

                glTexImage3D(texture_target, tex_image_.level, tex_image_.internalformat, tex_image_.size[0],
                             tex_image_.size[1], tex_image_.size[2], tex_image_.border, tex_image_.format,
                             tex_image_.type, texture_data);
                glGenerateMipmap(texture_target);
                // restore texture status
                glBindTexture(texture_target, 0);
            };
        }
    }
    Texture(const Texture &texture) { *this = texture; }
    Texture(Texture &&texture) noexcept { *this = std::move(texture); }
    Texture &operator=(const Texture &texture) {
        if (this == &texture) {
            return *this;
        }
        TextureTrait::operator=(texture);
        create_texture_ = texture.create_texture_;
        param_list_ = texture.param_list_;
        tex_image_ = texture.tex_image_;
        return *this;
    }
    Texture &operator=(Texture &&texture) noexcept {
        if (this != &texture) {
            TextureTrait::operator=(std::move(texture));
            create_texture_ = std::move(texture.create_texture_);
            param_list_ = std::move(texture.param_list_);
            tex_image_ = texture.tex_image_;
        }
        return *this;
    }
    void createTexture(const GLTexImage<DIM> &tex_img) { createTexture(tex_img, param_list_); }
    void createTexture(const GLTexImage<DIM> &tex_img, const std::vector<GLTextureParameter> &params,
                       void *data = nullptr) {
        tex_image_ = tex_img;
        param_list_ = params;
        releaseTexture();
        create_texture_(data);
        VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(const Eigen::Vector3f &color) {
        uint8_t single_color[4] = {static_cast<uint8_t>(color.x() * 255), static_cast<uint8_t>(color.y() * 255),
                                   static_cast<uint8_t>(color.z() * 255), 255};

        cv::Mat img = cv::Mat(1, 1, CV_8U, single_color);
        tex_image_.size = {1, 1};
        releaseTexture();
        create_texture_(img.data);
        VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(const std::string &texture_path, bool flip = false) {
        cv::Mat img = imread(texture_path, cv::IMREAD_UNCHANGED);
        if (img.channels() == 1) {
            tex_image_.format = GL_RED;
        } else if (img.channels() == 2) {
            tex_image_.format = GL_RG;
        } else if (img.channels() == 3) {
            tex_image_.format = GL_BGR;
        } else if (img.channels() == 4) {
            tex_image_.format = GL_BGRA;
        }
        if (flip)
            cv::flip(img, img, 0);
        tex_image_.size = {img.cols, img.rows};
        releaseTexture();
        create_texture_(img.data);
        VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(const uint8_t *data, size_t data_bytes, bool flip = false) {
        std::vector<uint8_t> img_data(data, data + data_bytes);
        cv::Mat img = cv::imdecode(cv::Mat(img_data), cv::IMREAD_UNCHANGED);
        if (img.channels() == 1) {
            tex_image_.format = GL_RED;
        } else if (img.channels() == 2) {
            tex_image_.format = GL_RG;
        } else if (img.channels() == 3) {
            tex_image_.format = GL_BGR;
        } else if (img.channels() == 4) {
            tex_image_.format = GL_BGRA;
        }
        if (flip)
            cv::flip(img, img, 0);
        // cvtColor(img, img, cv::COLOR_BGR2RGB);
        // tex_image.format = format;
        tex_image_.size = {img.cols, img.rows};
        releaseTexture();
        create_texture_(img.data);
        VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(const cv::Mat &img) {
        GLenum format;
        if (img.channels() == 3) {
            format = GL_BGR;
        } else if (img.channels() == 4) {
            format = GL_BGRA;
        }
        tex_image_.size = {img.cols, img.rows};
        tex_image_.format = format;
        releaseTexture();
        create_texture_(img.data);
        VirtualTexture::instance().increaseTextureRef(texture_id);
    }
    void createTexture(const std::string &texture_path, const std::vector<GLTextureParameter> &params,
                       bool flip = false) {
        param_list_ = params;
        createTexture(texture_path, flip);
    }
    void createTexture(const uint8_t *data, size_t data_bytes, const std::vector<GLTextureParameter> &params,
                       bool flip = false) {
        param_list_ = params;
        createTexture(data, data_bytes, flip);
    }
    utils::Image readToImage(int mip_level = 0) const {
        Eigen::Vector<size_t, DIM> mip_size;
        for (int i = 0; i < DIM; ++i) {
            // each mip level is equal to right shift
            mip_size(i) = (tex_image_.size[i] >> mip_level);
        }
        utils::Image image(mip_size, tex_image_.channelNum(), tex_image_.elementBytes());
        if (valid()) {
            glBindTexture(texture_target, texture_id);
            glGetTexImage(texture_target, mip_level, tex_image_.format, tex_image_.type, image.data());
        }
        return image;
    }
    Eigen::VectorXf sample(const Eigen::Vector<float, DIM> &uv, int mip_level = 0) const {
        utils::Image image = readToImage(mip_level);
        Eigen::VectorXf color;
        // use (1 << DIM) pixel avg data
        Eigen::Vector<size_t, DIM> int_v[2];
        for (int i = 0; i < DIM; ++i) {
            // each mip level is equal to right shift
            float pos = uv(i) * (tex_image_.size[i] >> mip_level);
            int_v[0](i) = std::floor(pos);
            int_v[1](i) = std::ceil(pos);
        }
        size_t total_num = (1 << DIM);
        // bit 1 represent max_v(aka int_v[1]), bit 0 represent min_v(aka int_v[0])
        for (size_t i = 0; i < total_num; ++i) {
            Eigen::VectorX<size_t> index(DIM);
            for (size_t j = 0; j < DIM; ++j) {
                if (i & (1 << j))
                    index(j) = int_v[1](j);
                else
                    index(j) = int_v[0](j);
            }
            Eigen::VectorXf p = image.pixel(index);
            if (color.size() != p.size()) {
                color.resize(color.size());
                color.setZero();
            }
            color += p;
        }
        return color / (2 * DIM);
    }
    using TextureTrait::bindTexture;
    static void bindTexture(GLenum target, GLenum targeType, GLuint textureId) {
        glActiveTexture(target);
        glBindTexture(targeType, textureId);
    }
    static void releaseResource(GLuint texture_id) { glDeleteTextures(1, &texture_id); }
    const GLTexImage<DIM> &texImage() const { return tex_image_; }
    const std::vector<GLTextureParameter> &texParameters() const { return param_list_; }
    ~Texture() override = default;

private:
    std::vector<GLTextureParameter> param_list_;
    std::function<void(void *)> create_texture_;
    GLTexImage<DIM> tex_image_;
};

using Texture1D = Texture<1>;
using Texture2D = Texture<2>;
using Texture3D = Texture<3>;

class TextureCubeMap : public TextureTrait {
public:
    TextureCubeMap();
    TextureCubeMap(const TextureCubeMap &texture);
    TextureCubeMap(TextureCubeMap &&texture) noexcept;
    TextureCubeMap &operator=(const TextureCubeMap &texture);

    TextureCubeMap &operator=(TextureCubeMap &&texture) noexcept;

    void createTexture(const std::array<std::string, 6> &cube_map);
    void loadCubeMapPixels(const std::array<std::string, 6> &cube_map, std::pair<int, int> &wh,
                           std::vector<Eigen::Vector3f> &pixels);
    ~TextureCubeMap() override = default;

private:
    std::vector<GLTextureParameter> param_list_;
    std::function<void(const std::array<std::string, 6> &)> create_texture_;
    std::array<GLenum, 6> data_format_;
    std::array<GLenum, 6> data_type_;
};

/// \brief Texture that views a GL_TEXTURE_BUFFER as a 1-D texel array (samplerBuffer in GLSL).
/// Attach to a TextureBufferObject (from renderer.h) via create().
class TextureBuffer : public TextureTrait {
public:
    TextureBuffer() = default;
    TextureBuffer(const TextureBuffer &) = default;
    TextureBuffer(TextureBuffer &&) noexcept = default;
    TextureBuffer &operator=(const TextureBuffer &) = default;
    TextureBuffer &operator=(TextureBuffer &&) noexcept = default;

    void create(GLuint buffer_id, GLenum internal_format = GL_RGBA32F);

    ~TextureBuffer() override = default;
};

/// Captures a Texture2D as a cv::Mat (RGBA, flipped to top-down).
cv::Mat captureTexture(const Texture2D &tex);

} // namespace render
} // namespace vernon

#endif
