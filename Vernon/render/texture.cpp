#include "texture.h"
#include "logger/logger.h"

namespace vernon {
namespace render {

void VirtualTexture::increaseTextureRef(GLuint texture_id) {
    if (texture_page_table.find(texture_id) == texture_page_table.end())
        texture_page_table[texture_id] = 0;
    ++texture_page_table[texture_id];
}

void VirtualTexture::decreaseTextureRef(GLuint texture_id) {
    if (texture_page_table.find(texture_id) != texture_page_table.end()) {
        --texture_page_table[texture_id];
        // utils::println("decrease texture {}, ref={}", texture_id, texture_page_table[texture_id]);
        if (!texture_page_table[texture_id]) {
            deallocateTexture(texture_id);
            texture_page_table.erase(texture_id);
        }
    }
}

VirtualTexture::~VirtualTexture() {
    utils::println("virtual texture deconstruct");
    deallocateAllTexture();
}

void VirtualTexture::deallocateAllTexture() {
    for (auto it = texture_page_table.begin(); it != texture_page_table.end(); ++it) {
        utils::println("texture ref = {}, delete texture {}", it->second, it->first);
        deallocateTexture(it->first);
    }
}

void VirtualTexture::deallocateTexture(GLuint texture_id) {
    VernonOpenGLBackend.glDeleteTextures(1, &texture_id);
    utils::println("texture {} release", texture_id);
}

TextureCubeMap::TextureCubeMap() {
    _valid = false;
    param_list = {{GL_TEXTURE_MIN_FILTER, GL_LINEAR},
                  {GL_TEXTURE_MAG_FILTER, GL_LINEAR},
                  {GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE},
                  {GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE},
                  {GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE}};
    texture_target = GL_TEXTURE_CUBE_MAP;
    create_texture = [this](const std::array<std::string, 6> &cube_map) {
        glGenTextures(1, &texture_id);
        glBindTexture(texture_target, texture_id);

        for (auto &param : param_list) {
            glTexParameteri(texture_target, param.parameter_name, param.parameter);
        }

        // macOS-safe
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        for (int i = 0; i < 6; i++) {
            cv::Mat img = imread(cube_map[i], cv::IMREAD_COLOR);
            cvtColor(img, img, cv::COLOR_BGR2RGB);
            GLsizei width = img.cols;
            GLsizei height = img.rows;
            // NOTE: Use RGBA internal format for cubemaps.
            // macOS OpenGL has a driver bug where GL_RGB cubemaps
            // with mipmaps produce black +X face.
            glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, 0, GL_RGBA8, width, height, 0, GL_RGB, GL_UNSIGNED_BYTE,
                         img.data);
        }
        // generate mipmaps ONCE, after all faces exist
        glGenerateMipmap(texture_target);
        // restore texture status
        glBindTexture(texture_target, 0);
    };
}

void TextureCubeMap::createTexture(const std::array<std::string, 6> &cube_map) {
    releaseTexture();
    create_texture(cube_map);
    _valid = true;
    utils::println("cube map id = {}", texture_id);
    VirtualTexture::instance().increaseTextureRef(texture_id);
}

void TextureCubeMap::loadCubeMapPixels(const std::array<std::string, 6> &cube_map, std::pair<int, int> &wh,
                                       std::vector<Eigen::Vector3f> &pixels) {
    for (size_t i = 0; i < cube_map.size(); i++) {
        cv::Mat img = imread(cube_map[i], cv::IMREAD_COLOR);
        cvtColor(img, img, cv::COLOR_BGR2RGB);
        GLsizei width = img.cols;
        GLsizei height = img.rows;
        wh.first = width;
        wh.second = height;
        if (i == 0) {
            pixels.resize(cube_map.size() * width * height);
        }
        for (int j = 0; j < height; ++j) {
            for (int k = 0; k < width; ++k) {
                Eigen::Vector3f rgb(static_cast<float>(img.at<cv::Vec3b>(j, k)[0]) / 255.0f,
                                    static_cast<float>(img.at<cv::Vec3b>(j, k)[1]) / 255.0f,
                                    static_cast<float>(img.at<cv::Vec3b>(j, k)[2]) / 255.0f);
                int index = i * height * width + j * width + k;
                // pixels.emplace_back(rgb);
                pixels[index] = rgb;
            }
        }
    }
    // cout<<pixels.size()<<endl;
}

cv::Mat captureTexture(const Texture2D &tex) {
    const auto &tex_image = tex.texImage();
    int width = tex_image.size[0];
    int height = tex_image.size[1];
    bool is_depth = (tex_image.format == GL_DEPTH_COMPONENT || tex_image.format == GL_DEPTH_STENCIL);

    GLuint tmp_fbo;
    glGenFramebuffers(1, &tmp_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, tmp_fbo);

    cv::Mat result;
    if (is_depth) {
        glFramebufferTexture(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, tex.textureId(), 0);
        cv::Mat depth(height, width, CV_32FC1);
        glReadPixels(0, 0, width, height, GL_DEPTH_COMPONENT, GL_FLOAT, depth.data);
        cv::flip(depth, depth, 0);
        depth.convertTo(result, CV_8UC1, 255.0);
        cv::cvtColor(result, result, cv::COLOR_GRAY2BGRA);
    } else {
        glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, tex.textureId(), 0);
        result = cv::Mat(height, width, CV_8UC4);
        glReadPixels(0, 0, width, height, GL_BGRA, GL_UNSIGNED_BYTE, result.data);
        cv::flip(result, result, 0);
    }

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &tmp_fbo);
    return result;
}

} // namespace render
} // namespace vernon
