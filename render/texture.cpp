#include "texture.h"
using namespace std;
using namespace cv;
using namespace Eigen;

namespace Vernon {

void TextureEntry::loadTexture(const std::string &path, const std::initializer_list<GLTextureParameter> &plist) {
    texture_content = imread(path, IMREAD_COLOR);
    cvtColor(texture_content, texture_content, COLOR_BGR2RGB);
    GLsizei height = texture_content.rows;
    for (int i = 0; i < height / 2; ++i) {
        Mat tmp = texture_content.row(i).clone();
        texture_content.row(i) = texture_content.row(height - 1 - i) + 0;
        texture_content.row(height - 1 - i) = tmp + 0;
    }
    _loadTexture(plist.begin(), plist.end());
}

void TextureEntry::loadTexture(const Eigen::Vector3f &color, const std::initializer_list<GLTextureParameter> &plist) {
    uint8_t single_color[4] = {static_cast<uint8_t>(color.x() * 255), static_cast<uint8_t>(color.y() * 255),
                               static_cast<uint8_t>(color.z() * 255), 255};
    texture_content = cv::Mat(1, 1, CV_8U, single_color);
    _loadTexture(plist.begin(), plist.end());
}

void TextureEntry::loadTexture(uint8_t *data, size_t data_bytes,
                               const std::initializer_list<GLTextureParameter> &plist) {
    vector<uint8_t> texture_data(data, data + data_bytes);
    texture_content = imdecode(cv::Mat(texture_data), IMREAD_COLOR);
    cvtColor(texture_content, texture_content, COLOR_BGR2RGB);
    GLsizei height = texture_content.rows;
    for (int i = 0; i < height / 2; ++i) {
        Mat tmp = texture_content.row(i).clone();
        texture_content.row(i) = texture_content.row(height - 1 - i) + 0;
        texture_content.row(height - 1 - i) = tmp + 0;
    }
    _loadTexture(plist.begin(), plist.end());
}

void TextureEntry::loadTexture(const cv::Mat &content, const std::initializer_list<GLTextureParameter> &plist) {
    texture_content = content;
    _loadTexture(plist.begin(), plist.end());
}

void TextureEntry::loadTexture(const std::string &path, const std::vector<GLTextureParameter> &plist) {
    texture_content = imread(path, IMREAD_COLOR);
    cvtColor(texture_content, texture_content, COLOR_BGR2RGB);
    GLsizei height = texture_content.rows;
    for (int i = 0; i < height / 2; ++i) {
        Mat tmp = texture_content.row(i).clone();
        texture_content.row(i) = texture_content.row(height - 1 - i) + 0;
        texture_content.row(height - 1 - i) = tmp + 0;
    }
    _loadTexture(plist.begin(), plist.end());
}

void TextureEntry::loadTexture(const Eigen::Vector3f &color, const std::vector<GLTextureParameter> &plist) {
    uint8_t single_color[4] = {static_cast<uint8_t>(color.x() * 255), static_cast<uint8_t>(color.y() * 255),
                               static_cast<uint8_t>(color.z() * 255), 255};

    texture_content = cv::Mat(1, 1, CV_8U, single_color);
    _loadTexture(plist.begin(), plist.end());
}

void TextureEntry::loadTexture(uint8_t *data, size_t data_bytes, const std::vector<GLTextureParameter> &plist) {
    vector<uint8_t> texture_data(data, data + data_bytes);
    texture_content = imdecode(cv::Mat(texture_data), IMREAD_COLOR);
    cvtColor(texture_content, texture_content, COLOR_BGR2RGB);
    GLsizei height = texture_content.rows;
    for (int i = 0; i < height / 2; ++i) {
        Mat tmp = texture_content.row(i).clone();
        texture_content.row(i) = texture_content.row(height - 1 - i) + 0;
        texture_content.row(height - 1 - i) = tmp + 0;
    }
    _loadTexture(plist.begin(), plist.end());
}

void TextureEntry::loadTexture(const cv::Mat &content, const std::vector<GLTextureParameter> &plist) {
    texture_content = content;
    _loadTexture(plist.begin(), plist.end());
}

void TextureEntry::bindTexture(GLenum sampler_targe) {
    if (valid) {
        glActiveTexture(sampler_targe);
        glBindTexture(texture_target, texture_id);
    }
}

TextureEntry::TextureEntry(const TextureEntry &te) {
    texture_target = te.texture_target;
    valid = false;
    if (te.valid) {
        texture_content = te.texture_content;
        _loadTexture(te.param_list.begin(), te.param_list.end());
        std::cout << "texture copy" << std::endl;
    }
}

TextureEntry &TextureEntry::operator=(const TextureEntry &te) {
    texture_target = te.texture_target;
    valid = false;
    if (te.valid) {
        texture_content = te.texture_content;
        _loadTexture(te.param_list.begin(), te.param_list.end());
        std::cout << "texture assign" << std::endl;
    }
    return *this;
}

Eigen::Vector3f TextureEntry::samplePixel(int i, int j) {
    return Vector3f(static_cast<float>(texture_content.at<Vec3b>(i, j)[0]) / 255.0f,
                    static_cast<float>(texture_content.at<Vec3b>(i, j)[1]) / 255.0f,
                    static_cast<float>(texture_content.at<Vec3b>(i, j)[2]) / 255.0f);
}

void TextureEntry::releaseTexture() {
    if (valid) {
        std::cout << "release texture=" << texture_id << std::endl;
        glDeleteTextures(1, &texture_id);
    }
}

TextureEntry::~TextureEntry() {
    std::cout << "deconstruct texture entry" << std::endl;
    releaseTexture();
}

/*Texture::Texture() {}

GLuint Texture::loadTexture(uint8_t *image_data, size_t bytes_size, ImageType type) {
    vector<uint8_t> data(image_data, image_data + bytes_size);
    cv::Mat img = imdecode(cv::Mat(data), IMREAD_COLOR);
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
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB, GL_UNSIGNED_BYTE, img.data);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
    return textureId;
}

GLuint Texture::loadTexture(uint8_t *image_data, size_t bytes_size, ImageType type,
                            vector<pair<GLenum, GLuint>> &texParam) {
    vector<uint8_t> data(image_data, image_data + bytes_size);
    cv::Mat img = imdecode(cv::Mat(data), IMREAD_COLOR);
    cvtColor(img, img, COLOR_BGR2RGB);
    GLsizei width = img.cols;
    GLsizei height = img.rows;

    GLuint textureId;
    glGenTextures(1, &textureId);
    glBindTexture(GL_TEXTURE_2D, textureId);
    for (auto &param : texParam) {
        glTexParameteri(GL_TEXTURE_2D, param.first, param.second);
    }
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB, GL_UNSIGNED_BYTE, img.data);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
    return textureId;
}

GLuint Texture::loadTexture(const string &name) {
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
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB, GL_UNSIGNED_BYTE, img.data);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
    return textureId;
}

GLuint Texture::loadTexture(string &name, vector<pair<GLenum, GLuint>> &texParam) {
    Mat img = imread(name, IMREAD_COLOR);
    cvtColor(img, img, COLOR_BGR2RGB);
    GLsizei width = img.cols;
    GLsizei height = img.rows;

    GLuint textureId;
    glGenTextures(1, &textureId);
    glBindTexture(GL_TEXTURE_2D, textureId);
    for (auto &param : texParam) {
        glTexParameteri(GL_TEXTURE_2D, param.first, param.second);
    }
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB, GL_UNSIGNED_BYTE, img.data);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
    return textureId;
}

GLuint Texture::loadCubeMapTexture(const vector<string> &cube_map) {
    GLuint textureID;
    glGenTextures(1, &textureID);
    glBindTexture(GL_TEXTURE_CUBE_MAP, textureID);

    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
    for (size_t i = 0; i < cube_map.size(); i++) {
        Mat img = imread(cube_map[i], IMREAD_COLOR);
        cvtColor(img, img, COLOR_BGR2RGB);
        GLsizei width = img.cols;
        GLsizei height = img.rows;
        glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, 0, GL_RGB, width, height, 0, GL_RGB, GL_UNSIGNED_BYTE,
                     img.data);
        glGenerateMipmap(GL_TEXTURE_CUBE_MAP);
    }

    glBindTexture(GL_TEXTURE_2D, 0);

    return textureID;
}

GLuint Texture::createTexture(Eigen::Vector3f &color) {
    uint8_t single_color[4] = {static_cast<uint8_t>(color.x() * 255), static_cast<uint8_t>(color.y() * 255),
                               static_cast<uint8_t>(color.z() * 255), 255};
    GLuint textureId;
    glGenTextures(1, &textureId);
    glBindTexture(GL_TEXTURE_2D, textureId);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, 1, 1, 0, GL_RGB, GL_UNSIGNED_BYTE, single_color);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
    return textureId;
}

void Texture::bindTexture(GLenum target, GLenum targeType, GLuint textureId) {
    glActiveTexture(target);
    glBindTexture(targeType, textureId);
}

void Texture::loadCubeMapPixels(const vector<string> &cube_map, vector<Vector3f> &pixels) {
    for (size_t i = 0; i < cube_map.size(); i++) {
        Mat img = imread(cube_map[i], IMREAD_COLOR);
        cvtColor(img, img, COLOR_BGR2RGB);
        GLsizei width = img.cols;
        GLsizei height = img.rows;
        if (i == 0) {
            pixels.resize(cube_map.size() * width * height);
        }
        for (int j = 0; j < height; ++j) {
            for (int k = 0; k < width; ++k) {
                Vector3f rgb(static_cast<float>(img.at<Vec3b>(j, k)[0]) / 255.0f,
                             static_cast<float>(img.at<Vec3b>(j, k)[1]) / 255.0f,
                             static_cast<float>(img.at<Vec3b>(j, k)[2]) / 255.0f);
                int index = i * height * width + j * width + k;
                // pixels.emplace_back(rgb);
                pixels[index] = rgb;
            }
        }
    }
    // cout<<pixels.size()<<endl;
}

pair<int, int> Texture::getCubeMapWH(const vector<string> &cube_map) {
    pair<int, int> wh;
    Mat img = imread(cube_map[0], IMREAD_COLOR);
    wh.first = img.cols;
    wh.second = img.rows;
    return wh;
}*/

void VirtualTexture::increaseTextureRef(GLuint texture_id) {
    if (texture_page_table.find(texture_id) == texture_page_table.end())
        texture_page_table[texture_id] = 0;
    ++texture_page_table[texture_id];
}

void VirtualTexture::decreaseTextureRef(GLuint texture_id) {
    if (texture_page_table.find(texture_id) != texture_page_table.end()) {
        --texture_page_table[texture_id];
        if (texture_page_table[texture_id] == 0) {
            deallocateTexture(texture_id);
            texture_page_table.erase(texture_id);
        }
    }
}

VirtualTexture::~VirtualTexture() { deallocateAllTexture(); }

void VirtualTexture::deallocateAllTexture() {
    for (auto it = texture_page_table.begin(); it != texture_page_table.end(); ++it) {
        std::cout << "texture ref = " << it->second << ", delete texture" << std::endl;
        deallocateTexture(it->first);
    }
}

void VirtualTexture::deallocateTexture(GLuint texture_id) {
    GLuint tex_id = texture_id;
    glDeleteTextures(1, &tex_id);
}

TextureCubeMap::TextureCubeMap() {
    valid = false;
    param_list = {{GL_TEXTURE_WRAP_S, GL_REPEAT},
                  {GL_TEXTURE_WRAP_T, GL_REPEAT},
                  {GL_TEXTURE_WRAP_R, GL_REPEAT},
                  {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                  {GL_TEXTURE_MAG_FILTER, GL_LINEAR}};
    texture_target = GL_TEXTURE_CUBE_MAP;
    create_texture = [this](GLsizei size[6][2], void *texture_data[6]) {
        glGenTextures(1, &texture_id);
        glBindTexture(texture_target, texture_id);

        for (auto &param : param_list) {
            glTexParameteri(texture_target, param.parameter_name, param.parameter);
        }
        for (int i = 0; i < 6; i++) {
            glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, 0, data_format[i], size[i][0], size[i][1], 0,
                         data_format[i], data_type[i], texture_data[i]);
            glGenerateMipmap(texture_target);
        }
        // restore texture status
        glBindTexture(texture_target, 0);
    };
}

void TextureCubeMap::createTexture(const std::vector<std::string> &cube_map) {
    if (cube_map.size() != 6) {
        std::cout << "cube map must have 6 texture" << std::endl;
        return;
    }
    GLsizei size[6][2];
    void *texture_data[6];
    for (size_t i = 0; i < cube_map.size(); i++) {
        Mat img = imread(cube_map[i], IMREAD_COLOR);
        cvtColor(img, img, COLOR_BGR2RGB);
        GLsizei width = img.cols;
        GLsizei height = img.rows;
        size[i][0] = width;
        size[i][1] = height;
        data_format[i] = GL_RGB;
        data_type[i] = GL_UNSIGNED_BYTE;
        texture_data[i] = img.data;
    }
    create_texture(size, texture_data);
    VirtualTexture::instance().increaseTextureRef(texture_id);
}

void TextureCubeMap::loadCubeMapPixels(const std::vector<std::string> &cube_map, std::pair<int, int> &wh,
                                       std::vector<Eigen::Vector3f> &pixels) {
    for (size_t i = 0; i < cube_map.size(); i++) {
        Mat img = imread(cube_map[i], IMREAD_COLOR);
        cvtColor(img, img, COLOR_BGR2RGB);
        GLsizei width = img.cols;
        GLsizei height = img.rows;
        wh.first = width;
        wh.second = height;
        if (i == 0) {
            pixels.resize(cube_map.size() * width * height);
        }
        for (int j = 0; j < height; ++j) {
            for (int k = 0; k < width; ++k) {
                Vector3f rgb(static_cast<float>(img.at<Vec3b>(j, k)[0]) / 255.0f,
                             static_cast<float>(img.at<Vec3b>(j, k)[1]) / 255.0f,
                             static_cast<float>(img.at<Vec3b>(j, k)[2]) / 255.0f);
                int index = i * height * width + j * width + k;
                // pixels.emplace_back(rgb);
                pixels[index] = rgb;
            }
        }
    }
    // cout<<pixels.size()<<endl;
}

} // namespace Vernon
