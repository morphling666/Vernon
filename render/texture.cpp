#include "texture.h"
using namespace std;
using namespace cv;
using namespace Eigen;

namespace Vernon {

TextureEntry::TextureEntry(const std::string &path, TextureType type) {
    loadTexture(path, type);
    generateTexture();
}

TextureEntry::TextureEntry(const TextureEntry &te) {
    tex_type = te.tex_type;
    tex_id = te.tex_id;
    tex_path = te.tex_path;
    img = te.img;
}

TextureEntry &TextureEntry::operator=(const TextureEntry &te) {
    tex_type = te.tex_type;
    tex_id = te.tex_id;
    tex_path = te.tex_path;
    img = te.img;
    return *this;
}

Eigen::Vector3f TextureEntry::samplePixel(int i, int j) {
    return Vector3f(
            static_cast<float>(img.at<Vec3b>(i, j)[0]) / 255.0f,
            static_cast<float>(img.at<Vec3b>(i, j)[1]) / 255.0f,
            static_cast<float>(img.at<Vec3b>(i, j)[2]) / 255.0f);
}

void TextureEntry::loadTexture(const std::string &path, TextureType type) {
    tex_type = type;
    tex_path = path;
    img = imread(path, IMREAD_COLOR);
    cvtColor(img, img, COLOR_BGR2RGB);
    GLsizei height = img.rows;
    for (int i = 0; i < height / 2; ++i) {
        Mat tmp = img.row(i).clone();
        img.row(i) = img.row(height - 1 - i) + 0;
        img.row(height - 1 - i) = tmp + 0;
    }
}

void TextureEntry::generateTexture() {
    GLsizei width = img.cols;
    GLsizei height = img.rows;
    // create texture on GPU
    glGenTextures(1, &tex_id);
    glBindTexture(GL_TEXTURE_2D, tex_id);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
//    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
//    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, 7);
//    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER,
//                    GL_LINEAR_MIPMAP_LINEAR);
//    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB,
                 GL_UNSIGNED_BYTE, img.data);
    glGenerateMipmap(GL_TEXTURE_2D);
    // restore texture status
    glBindTexture(GL_TEXTURE_2D, 0);
}

void TextureEntry::bindTexture(GLenum target, GLenum targeType) {
    glActiveTexture(target);
    glBindTexture(targeType, tex_id);
}

Texture::Texture() {}

GLuint Texture::loadTexture(uint8_t *image_data, size_t bytes_size,
                            ImageType type) {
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
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER,
                    GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB,
                 GL_UNSIGNED_BYTE, img.data);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
    return textureId;
}

GLuint Texture::loadTexture(uint8_t *image_data, size_t bytes_size,
                            ImageType type,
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
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB,
                 GL_UNSIGNED_BYTE, img.data);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
    return textureId;
}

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

GLuint Texture::loadTexture(string &name,
                            vector<pair<GLenum, GLuint>> &texParam) {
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
        glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, 0, GL_RGB, width,
                     height, 0, GL_RGB, GL_UNSIGNED_BYTE, img.data);
        glGenerateMipmap(GL_TEXTURE_CUBE_MAP);
    }

    glBindTexture(GL_TEXTURE_2D, 0);

    return textureID;
}

GLuint Texture::createTexture(Eigen::Vector3f &color) {
    uint8_t single_color[4] = {static_cast<uint8_t>(color.x() * 255),
                               static_cast<uint8_t>(color.y() * 255),
                               static_cast<uint8_t>(color.z() * 255), 255};
    GLuint textureId;
    glGenTextures(1, &textureId);
    glBindTexture(GL_TEXTURE_2D, textureId);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER,
                    GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, 1, 1, 0, GL_RGB, GL_UNSIGNED_BYTE,
                 single_color);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
    return textureId;
}

void Texture::bindTexture(GLenum target, GLenum targeType, GLuint textureId) {
    glActiveTexture(target);
    glBindTexture(targeType, textureId);
}

void Texture::loadCubeMapPixels(vector<string> &cube_map,
                                vector<Vector3f> &pixels) {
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
                Vector3f rgb(
                    static_cast<float>(img.at<Vec3b>(j, k)[0]) / 255.0f,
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

pair<int, int> Texture::getCubeMapWH(vector<string> &cube_map) {
    pair<int, int> wh;
    Mat img = imread(cube_map[0], IMREAD_COLOR);
    wh.first = img.cols;
    wh.second = img.rows;
    return wh;
}

}
