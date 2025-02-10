#pragma once
#include "logger/logger.h"

#include <Eigen/Eigen>
#include <unordered_map>
#include <unordered_set>
#include <vector>
using namespace Vernon;

namespace psim {

enum DataType { FP16, FP32 };

inline constexpr double operator""_MB(long double value) { return value * (1 << 20); }

inline constexpr double operator""_MB(unsigned long long value) { return value * (1 << 20); }

inline constexpr double operator""_KB(long double value) { return value * (1 << 10); }

inline constexpr double operator""_KB(unsigned long long value) { return value * (1 << 10); }

inline std::unordered_map<DataType, int> data_bytes = {{FP16, 2}, {FP32, 4}};

using Capacity = double;

using VAddress = size_t;

using TensorShape = Eigen::VectorXi;
using TensorIndex = Eigen::VectorXi;

inline size_t format_bytes(DataType type) { return data_bytes[type]; }

struct CacheBlock {
    struct Hash {
        size_t operator()(const CacheBlock &cache_block) {
            size_t seed = 0;
            return seed;
        }
    };
    bool operator==(const CacheBlock &cache_block) const {
        return parent_name == cache_block.parent_name && coord == cache_block.coord && shape == cache_block.shape;
    }
    TensorShape begin_dimension() const { return coord.cwiseProduct(shape); }
    TensorShape end_dimension() const { return begin_dimension() + shape; }
    size_t tensor_size() const {
        size_t size = 1;
        for (size_t i = 0; i < shape.size(); ++i) {
            size *= shape(i);
        }
        return size;
    }
    size_t tensor_bytes() const { return tensor_size() * format_bytes(data_type); }
    std::string parent_name;
    TensorIndex coord;
    TensorShape shape;
    DataType data_type;
    double weight;
    double dirty_weight;
    double time_stamp;
};

inline size_t linearize(const TensorIndex &coord, const TensorShape &extent_dim) {
    int dim_len = extent_dim.size();
    size_t linear_id = 0;
    for (int i = 0; i < dim_len; ++i) {
        linear_id += coord(i) * extent_dim.tail(dim_len - i - 1).prod();
    }
    return linear_id;
}

inline TensorIndex delinearize(size_t linear_id, const TensorShape &extent_dim) {
    int dim_len = extent_dim.size();
    TensorIndex coord(dim_len);
    for (int i = 0; i < dim_len; ++i) {
        size_t prod = extent_dim.tail(dim_len - i - 1).prod();
        coord(i) = linear_id / prod;
        linear_id %= prod;
    }
    return coord;
}

struct TensorBlock {
    std::vector<CacheBlock> cache_blocks(const TensorShape &tile_size, double ts) const {
        int dim_len = shape.size();
        std::vector<CacheBlock> blocks;
        TensorIndex index(dim_len);
        for (int i = 0; i < dim_len; ++i) {
            index(i) = std::ceil(static_cast<double>(shape(i)) / tile_size(i));
        }
        TensorIndex coord(dim_len);
        add_block(blocks, coord, tile_size, index, ts, 0);
        return blocks;
    }
    void add_block(std::vector<CacheBlock> &blocks, TensorIndex &coord, const TensorShape &tile_size,
                   const TensorIndex &index, double ts, int dim) const {
        int size = index.size();
        if (dim == size)
            return;
        for (int i = 0; i < index(dim); ++i) {
            coord(dim) = i;
            add_block(blocks, coord, tile_size, index, ts, dim + 1);
            if (dim == size - 1) {
                blocks.emplace_back(CacheBlock{name, coord, tile_size, data_type, 0, 0, ts});
            }
        }
    }
    size_t calc_block_num(const TensorShape &tile_size) const {
        int dim_len = shape.size();
        size_t num = 1;
        for (int i = 0; i < dim_len; ++i) {
            num *= std::ceil(static_cast<double>(shape(i)) / tile_size(i));
        }
        return num;
    }
    size_t linear_id(const TensorIndex &coord, const TensorShape &tile_size) const {
        int dim_len = coord.size();
        TensorShape extent_dim(dim_len);
        for (int i = 0; i < dim_len; ++i) {
            extent_dim(i) = (shape(i) + tile_size(i) - 1) / tile_size(i);
        }
        return linearize(coord, extent_dim);
    }
    size_t tensor_bytes() const { return tensor_size() * format_bytes(data_type); }
    size_t tensor_size() const {
        size_t size = 1;
        for (size_t i = 0; i < shape.size(); ++i) {
            size *= shape(i);
        }
        return size;
    }
    std::string name;
    TensorShape shape;
    DataType data_type;
};

using PageId = size_t;

class CacheModel {
public:
    CacheModel(double capacity, double dirty_threshold, size_t page_size_exp = 22)
        : _page_size_exp(page_size_exp), _dirty_bytes(0), _cur_bytes(0), _dirty_threshold(dirty_threshold),
          _capacity(capacity) {}
    void add_tensor(VAddress addr, const TensorBlock &tensor, double hit_bytes = 0) {
        PageId start_page_id = page_id(addr);
        PageId end_page_id = page_id(addr + tensor.tensor_bytes() - 1);
        for (PageId i = start_page_id; i <= end_page_id; ++i) {
            tensor_in_cache[i] = tensor.cache_blocks(tensor.shape, 0);
        }
    }
    void load(VAddress addr, const TensorBlock &tensor) {
        PageId start_page_id = page_id(addr);
        PageId end_page_id = page_id(addr + tensor.tensor_bytes() - 1);
        for (PageId i = start_page_id; i <= end_page_id; ++i) {
            if (tensor_in_cache.count(i)) {

            } else {
            }
        }
    }
    PageId page_id(VAddress addr) const {
        // page size is 4M
        return addr >> _page_size_exp;
    }

private:
    std::unordered_map<PageId, std::vector<CacheBlock>> tensor_in_cache;
    size_t _page_size_exp;
    double _dirty_bytes;
    double _capacity;
    double _dirty_threshold;
    double _cur_bytes;
};

} // namespace psim