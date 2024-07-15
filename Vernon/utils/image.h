#ifndef IMAGE_H
#define IMAGE_H

#include <array>
#include <eigen3/Eigen/Eigen>

namespace Vernon {
namespace Utils {

class Tensor {
public:
    Tensor() {}
    Tensor(const Eigen::VectorX<size_t> &size, size_t elem_bytes);
    void resize(const Eigen::VectorX<size_t> &size, size_t elem_bytes);
    void *data() const { return (void *)_data.data(); }
    template <typename T> T &operator()(const Eigen::VectorX<size_t> &index) {
        char *base_addr = (char *)data();
        return *reinterpret_cast<T *>(base_addr + linearize(index) * _elem_bytes);
    }
    template <typename T> const T &operator()(const Eigen::VectorX<size_t> &index) const {
        char *base_addr = (char *)data();
        return *reinterpret_cast<T *>(base_addr + linearize(index) * _elem_bytes);
    }
    size_t linearize(const Eigen::VectorX<size_t> &index) const;
    Eigen::VectorX<size_t> delinearize(size_t linear_id) const;

protected:
    Eigen::VectorX<size_t> _size;
    size_t _elem_bytes;
    size_t _total_bytes;
    std::vector<uint8_t> _data;
};

enum class ImageDataType { U8 = 1, F32 = 4 };

class Image : public Tensor {
public:
    Image(const Eigen::VectorX<size_t> &size, size_t channel_num, ImageDataType data_type);
    Eigen::VectorXf pixel(const Eigen::VectorX<size_t> &index) const;
    void setPixel(const Eigen::VectorX<size_t> &index, const Eigen::VectorXf &pixel);
    void showImage() const;
    void writeImage(const std::string &path) const;

protected:
    ImageDataType _type;
    size_t _channel_num;
};

} // namespace Utils
} // namespace Vernon

#endif
