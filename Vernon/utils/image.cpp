#include "image.h"
#include "logger/logger.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>

namespace vernon {
namespace utils {

Tensor::Tensor(const Eigen::VectorX<size_t> &size, size_t elem_bytes) : _elem_bytes(elem_bytes) {
    _total_bytes = elem_bytes;
    int dim_len = size.size();
    _size.resize(dim_len);
    for (int i = 0; i < dim_len; ++i) {
        _size(i) = size(i);
        _total_bytes *= _size(i);
    }
    _data.resize(_total_bytes, 0);
}

void Tensor::resize(const Eigen::VectorX<size_t> &size, size_t elem_bytes) {
    _elem_bytes = elem_bytes;
    _total_bytes = elem_bytes;
    int dim_len = size.size();
    _size.resize(dim_len);
    for (int i = 0; i < dim_len; ++i) {
        _size(i) = size(i);
        _total_bytes *= _size(i);
    }
    _data.resize(_total_bytes, 0);
}

size_t Tensor::linearize(const Eigen::VectorX<size_t> &index) const {
    size_t dim_len = _size.size();
    size_t linear_id = 0;
    for (int i = 0; i < dim_len; ++i) {
        linear_id += index(i) * _size.tail(dim_len - i - 1).prod();
    }
    return linear_id;
}
Eigen::VectorX<size_t> Tensor::delinearize(size_t linear_id) const {
    size_t dim_len = _size.size();
    Eigen::VectorX<size_t> coord;
    for (int i = 0; i < dim_len; ++i) {
        size_t prod = _size.tail(dim_len - i - 1).prod();
        coord(i) = linear_id / prod;
        linear_id %= prod;
    }
    return coord;
}

Image::Image(const Eigen::VectorX<size_t> &size, size_t channel_num, ImageDataType data_type)
    : Tensor(), _channel_num(channel_num), _type(data_type) {
    int dim_len = size.size();
    Eigen::VectorX<size_t> full_size(dim_len + 1);
    for (int i = 0; i < dim_len; ++i)
        full_size(i) = size(i);
    full_size(dim_len) = channel_num;
    resize(full_size, static_cast<size_t>(data_type));
}

Eigen::VectorXf Image::pixel(const Eigen::VectorX<size_t> &index) const {
    size_t dim_len = _size.size();
    Eigen::VectorXf color(_channel_num);
    Eigen::VectorX<size_t> full_index(dim_len);
    full_index.setZero();
    for (size_t i = 0; i < index.size(); ++i) {
        full_index(i) = index(i);
    }
    for (size_t i = 0; i < _channel_num; ++i) {
        full_index(dim_len - 1) = i;
        size_t offset = linearize(full_index);
        char *base_addr = (char *)data();
        switch (_type) {
        case ImageDataType::U8:
            color(i) = *reinterpret_cast<uint8_t *>(base_addr + offset * _elem_bytes);
            break;
        case ImageDataType::F32:
            color(i) = *reinterpret_cast<float *>(base_addr + offset * _elem_bytes);
        default:
            break;
        }
    }
    return color;
}

void Image::setPixel(const Eigen::VectorX<size_t> &index, const Eigen::VectorXf &pixel) {
    size_t dim_len = _size.size();
    Eigen::VectorXf color(_channel_num);
    Eigen::VectorX<size_t> full_index(dim_len);
    full_index.setZero();
    for (size_t i = 0; i < index.size(); ++i) {
        full_index(i) = index(i);
    }
    for (size_t i = 0; i < _channel_num; ++i) {
        full_index(dim_len - 1) = i;
        size_t offset = linearize(full_index);
        char *base_addr = (char *)data();
        switch (_type) {
        case ImageDataType::U8:
            *reinterpret_cast<uint8_t *>(base_addr + offset * _elem_bytes) = static_cast<uint8_t>(pixel(i));
            break;
        case ImageDataType::F32:
            *reinterpret_cast<float *>(base_addr + offset * _elem_bytes) = pixel(i);
        default:
            break;
        }
    }
}

void Image::showImage() const {
    cv::Mat img(_size(0), _size(1), CV_8UC3);
    cv::imshow("image", img);
}

void Image::writeImage(const std::string &path) const {
    cv::Mat img(_size(0), _size(1), CV_8UC3);
    cv::imwrite(path, img);
}

} // namespace utils
} // namespace vernon
