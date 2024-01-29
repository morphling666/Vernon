#include "logger/logger.h"

#include <eigen3/Eigen/Eigen>
#include <vector>
#include <unordered_map>
#include <unordered_set>
using namespace Vernon;

enum DataType {FP16, FP32};

std::unordered_map<DataType, int> data_bytes = {{FP16, 2}, {FP32, 4}};

using TensorShape = Eigen::VectorXi;
using TensorIndex = Eigen::VectorXi;

struct CacheBlock {
    struct Hash {
        size_t operator()(const CacheBlock &cache_block) {
            size_t seed = 0;
            return seed;
        }
    };
    bool operator==(const CacheBlock &cache_block) const {
        return parent_name == cache_block.parent_name && coord == cache_block.coord &&
            shape == cache_block.shape;
    }
    TensorShape begin_dimension() const {
        return coord.cwiseProduct(shape);
    }
    TensorShape end_dimension() const {
        return begin_dimension() + shape;
    }
    size_t tensor_size() const {
        size_t size = 1;
        for (size_t i = 0; i < shape.size(); ++i) {
            size *= shape(i);
        }
        return size;
    }
    std::string parent_name;
    TensorIndex coord;
    TensorShape shape;
    double weight;
    double time_stamp;
};

size_t linearize(const TensorIndex &coord, const TensorShape &extent_dim) {
    int dim_len = extent_dim.size();
    size_t linear_id = 0;
    for (int i = 0; i < dim_len; ++i) {
        linear_id += coord(i) * extent_dim.tail(dim_len - i - 1).prod();
    }
    return linear_id;
}

TensorIndex delinearize(size_t linear_id, const TensorShape &extent_dim) {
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
                blocks.emplace_back(CacheBlock{name, coord, tile_size, 0, ts});
            }
        }
    }
    size_t linear_id(const TensorIndex &coord, const TensorShape &tile_size) const {
        int dim_len = coord.size();
        TensorShape extent_dim(dim_len);
        for (int i = 0; i < dim_len; ++i) {
            extent_dim(i) = (shape(i) + tile_size(i) - 1) / tile_size(i);
        }
        return linearize(coord, extent_dim);
    }
    size_t tensor_bytes() const {
        return tensor_size() * data_bytes[data_type];
    }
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


enum WorkloadType { DRAM_READ, DRAM_WRITE, L2_READ, L2_WRITE };

std::vector<double> workload;

class CacheModel {
public:
    CacheModel(double capacity): _time_stamp(0), _dirty_bytes(0), _cur_bytes(0), _capacity(capacity)  {}
    void add_tensor(const TensorBlock &tensor, double hit_bytes) {
        tensor_map[tensor.name] = tensor;
        tensor_in_cache[tensor.name]["anonymous"] = tensor.cache_blocks(tensor.shape, _time_stamp);
        tensor_in_cache[tensor.name]["anonymous"][0].weight = hit_bytes / tensor.tensor_bytes();
        _cur_bytes += hit_bytes;
    }
    void subdivide_tensor(const std::string &layer_name, const std::string &tensor_name, const TensorShape &tile_shape) {
        TensorBlock &tensor = tensor_map[tensor_name];
        tensor_in_cache[tensor.name][layer_name] = tensor.cache_blocks(tile_shape, _time_stamp);
        cacheblock_projection(tensor.name, "anonymous", layer_name);
        for (auto &cache_block: tensor_in_cache[tensor.name][layer_name]) {
            if (cache_block.weight > epsilon) {
                lru_list.emplace_back(&cache_block);
                std::list<CacheBlock *>::iterator iter = lru_list.end();
                --iter;
                iter_map[&cache_block] = iter;
            }
        }
    }
    void deallocate(const std::string &layer_name) {
        for (auto &layer_tensor: tensor_in_cache) {
            tensor_in_cache[layer_tensor.first].erase(layer_name);
        }
    }
    void load(const std::string &layer_name, const std::string &tensor_name,
            const TensorIndex &coord) {
        TensorShape &tile_size = tensor_in_cache[tensor_name][layer_name][0].shape;
        int linear_id = tensor_map[tensor_name].linear_id(coord, tile_size);
        CacheBlock &cache_block = tensor_in_cache[tensor_name][layer_name][linear_id];
        double weight = tensor_in_cache[tensor_name][layer_name][linear_id].weight;
        size_t tile_bytes = tile_size.prod() * data_bytes[tensor_map[tensor_name].data_type];
        double read_miss = (1 - weight) * tile_bytes;
        // load read miss bytes from DRAM
        workload[DRAM_READ] = read_miss;
        workload[L2_READ] = tile_bytes;
        _cur_bytes += read_miss;
        _time_stamp += 1;
        tensor_in_cache[tensor_name][layer_name][linear_id].time_stamp += 1;
        tensor_in_cache[tensor_name][layer_name][linear_id].weight = 1;
        auto iter = iter_map[&cache_block];
        lru_list.erase(iter);
        lru_list.push_front(&cache_block);
        std::vector<CacheBlock *> updated_cache_blocks = LRU_update(layer_name);
        // current cache size does not ecceed capacity
        if (!updated_cache_blocks.size())
            return;
        for (auto &layer_cache: tensor_in_cache[tensor_name]) {
            if (layer_cache.first != layer_name) {
                cacheblock_projection(tensor_name, layer_name, layer_cache.first);
            }
        }
    }
    void store(const std::string &layer_name, const std::string &tensor_name, const TensorIndex &coord) {
        TensorShape &tile_size = tensor_in_cache[tensor_name][layer_name][0].shape;
        int linear_id = tensor_map[tensor_name].linear_id(coord, tile_size);
        CacheBlock &cache_block = tensor_in_cache[tensor_name][layer_name][linear_id];
        size_t tile_bytes = tile_size.prod() * data_bytes[tensor_map[tensor_name].data_type];
        double weight = tensor_in_cache[tensor_name][layer_name][linear_id].weight;
        double write_miss = (1 - weight) * tile_bytes;
        _dirty_bytes += tile_bytes;
        _cur_bytes += write_miss;
        _time_stamp += 1;
        workload[L2_WRITE] = tile_bytes;
        tensor_in_cache[tensor_name][layer_name][linear_id].time_stamp += 1;
        tensor_in_cache[tensor_name][layer_name][linear_id].weight = 1;
        auto iter = iter_map[&cache_block];
        lru_list.erase(iter);
        lru_list.push_front(&cache_block);
        std::vector<CacheBlock *> updated_cache_blocks = LRU_update(layer_name);
        // current cache size does not ecceed capacity
        if (!updated_cache_blocks.size())
            return;
        for (auto &layer_cache: tensor_in_cache[tensor_name]) {
            if (layer_cache.first != layer_name) {
                cacheblock_projection(tensor_name, layer_name, layer_cache.first);
            }
        }
    }
    void cacheblock_projection(const std::string &tensor_name, const std::string &src_name, const std::string &dst_name) {
        TensorBlock &tensor_block = tensor_map[tensor_name];
        std::vector<CacheBlock> &src_cache_blocks = tensor_in_cache[tensor_name][src_name];
        std::vector<CacheBlock> &dst_cache_blocks = tensor_in_cache[tensor_name][dst_name];
        // get src tile shape
        // Utils::print("tensor name={}, projection from {} to {}\n", tensor_name, src_name, dst_name);
        TensorShape &src_cache_shape = src_cache_blocks[0].shape;
        // projection all dst cache block to src cache block
        for (int i = 0 ; i < dst_cache_blocks.size(); ++i) {
            CacheBlock &cache_block = dst_cache_blocks[i];
            TensorShape begin_dim = cache_block.begin_dimension();
            TensorShape end_dim = cache_block.end_dimension();
            int dim_len = begin_dim.size();
            TensorIndex begin_index_in_src(dim_len);
            TensorIndex end_index_in_src(dim_len);
            for (int j = 0; j < dim_len; ++j) {
                begin_index_in_src(j) = begin_dim(j) / src_cache_shape(j);
                end_index_in_src(j) = end_dim(j) / src_cache_shape(j);
            }
            TensorIndex block_coord(dim_len);
            double dst_tensor_size = 0;
            double dst_avg_ts = 0;
            // Utils::print("begin index={}\n", begin_index_in_src);
            // Utils::print("end index={}\n", end_index_in_src);
            recursive_update_weight(begin_index_in_src, end_index_in_src, src_cache_blocks, tensor_block,
                cache_block, block_coord, dst_tensor_size, dst_avg_ts, 0);
            cache_block.weight = dst_tensor_size / (cache_block.tensor_size() * data_bytes[tensor_map[tensor_name].data_type]);
            cache_block.time_stamp = dst_avg_ts / (cache_block.tensor_size() * data_bytes[tensor_map[tensor_name].data_type]);
            // Utils::print("weight={}, time_stamp={}\n", cache_block.weight, cache_block.time_stamp);
        }
    }
    void cache_status() {
        for (auto &layer_tensor: tensor_in_cache) {
            Utils::print("tensor name={}\n", layer_tensor.first);
            for (auto &tensor : layer_tensor.second) {
                Utils::print("layer name={}\n", tensor.first);
                Utils::print("cache shape={}\n", tensor.second[0].shape);
                int tile_num = tensor.second.size();
                for (int i = 0; i < tile_num; ++i) {
                    Utils::print("cache coord={}\n", tensor.second[i].coord);
                    Utils::print("cache weight={}\n", tensor.second[i].weight);
                }
            }
        }
    }
protected:
    std::vector<CacheBlock *> LRU_update(const std::string &layer_name) {
        std::vector<CacheBlock *> cache_blocks;
        while (_cur_bytes > (_capacity - epsilon)) {
            CacheBlock *cache_block = lru_list.back();
            double bytes = cache_block->weight * cache_block->tensor_size() *
                data_bytes[tensor_map[cache_block->parent_name].data_type];
            if (_cur_bytes - bytes > _capacity) {
                // remove cache block when not enough
                lru_list.pop_back();
                cache_block->weight = 0;
                _cur_bytes -= bytes;
            } else {
                double evict_bytes = _cur_bytes - _capacity;
                cache_block->weight = (bytes - evict_bytes) /
                    (cache_block->tensor_size() * data_bytes[tensor_map[cache_block->parent_name].data_type]);
                _cur_bytes = _capacity;
            }
            cache_blocks.emplace_back(cache_block);
        }
        return cache_blocks;
    }
    void recursive_update_weight(const TensorIndex &begin_index_in_src, const TensorIndex &end_index_in_src,
        const std::vector<CacheBlock> &src_cache_blocks, const TensorBlock &tensor_block, CacheBlock &cache_block,
        TensorIndex &block_coord, double &dst_tensor_size, double &dst_avg_ts, int dim) {
        int dim_len = begin_index_in_src.size();
        if (dim == dim_len)
            return;
        for (int i = begin_index_in_src(dim); i <= end_index_in_src(dim); ++i) {
            block_coord(dim) = i;
            recursive_update_weight(begin_index_in_src, end_index_in_src,
                src_cache_blocks, tensor_block, cache_block, block_coord, dst_tensor_size, dst_avg_ts, dim + 1);
            if (dim == dim_len - 1) {
                const TensorShape &src_shape = src_cache_blocks[0].shape;
                size_t linear_id_in_src = tensor_block.linear_id(block_coord, src_shape);
                TensorShape begin_dim = cache_block.begin_dimension();
                TensorShape end_dim = cache_block.end_dimension();
                size_t size = 1;
                for (int j = 0; j < dim_len; ++j) {
                    size_t low = std::max(block_coord(j) * src_shape(j), begin_dim(j));
                    size_t high = std::min((block_coord(j) + 1) * src_shape(j), end_dim(j));
                    size *= (high - low);
                    // Utils::print("low={}, high={}\n", low, high);
                }
                // Utils::print("block_coord={}\n", block_coord);
                double size_in_cache_block = src_cache_blocks[linear_id_in_src].weight *
                    size * data_bytes[tensor_map[cache_block.parent_name].data_type];
                dst_tensor_size += size_in_cache_block;
                dst_avg_ts += size_in_cache_block * src_cache_blocks[linear_id_in_src].time_stamp;
            }
        }
    }
    // <tensor name, <layer name, CacheBlock>>
    std::unordered_map<std::string, std::unordered_map<std::string, std::vector<CacheBlock>>> tensor_in_cache;
    std::unordered_map<std::string, TensorBlock> tensor_map;

    std::list<CacheBlock *> lru_list;
    std::unordered_map<CacheBlock *, std::list<CacheBlock *>::iterator> iter_map;
    double epsilon = 1e-10;
    double _time_stamp;
    double _dirty_bytes;
    double _cur_bytes;
    double _capacity;
};

struct LayerConfig {
    std::string name;
    std::unordered_map<std::string, TensorBlock> tensor;
    std::unordered_map<std::string, TensorShape> tile_shape;
};

class Kernel {
public:
    Kernel(CacheModel *cache_model, const LayerConfig& gemm1, const LayerConfig& gemm2)
        : _cache_model(cache_model), _gemm1(gemm1), _gemm2(gemm2) {
        for (auto it = gemm1.tensor.begin(); it != gemm1.tensor.end(); ++it) {
            cache_model->subdivide_tensor(gemm1.name, it->first, gemm1.tile_shape.at(it->first));
        }
        for (auto it = gemm2.tensor.begin(); it != gemm2.tensor.end(); ++it) {
            cache_model->subdivide_tensor(gemm2.name, it->first, gemm2.tile_shape.at(it->first));
        }
        cache_model->deallocate("anonymous");
    }
    void device_code() {
        // _cache_model->load(_gemm1.name, "A", TensorShape(0, 0, 0));
        // _cache_model->load(_gemm1.name, "B1", TensorShape(0, 0, 0));
        // _cache_model->load(_gemm2.name, "A", TensorShape(2, 2, 2));
        // _cache_model->load(_gemm2.name, "B2", TensorShape(2, 2, 2));
        // _cache_model->store(_gemm1.name, "C1", TensorShape(4, 6, 2));
        // _cache_model->store(_gemm2.name, "C2", TensorShape(1, 3, 4));
    }
protected:
    CacheModel *_cache_model;
    const LayerConfig& _gemm1;
    const LayerConfig& _gemm2;
};

// gemm1: A * B1 = C1
// gemm2: A * B2 = C2

int main() {
    double capacity = 16 * 1e6;
    CacheModel cache_model(capacity);
    // gemm 1 tensors
    TensorShape A(2);
    A << 2048, 4096;
    TensorShape B1(2);
    B1 << 4096, 1024;
    TensorShape C1(2);
    C1 << 2048, 1024;
    TensorShape B2(2);
    B2 << 4096, 2048;
    TensorShape C2(2);
    C2 << 2048, 2048;
    TensorBlock A_block{"A", A, FP16};
    TensorBlock B1_block{"B1", B1, FP16};
    TensorBlock C1_block{"C1", C1, FP16};

    TensorBlock B2_block{"B2", B2, FP16};
    TensorBlock C2_block{"C2", C2, FP16};
    cache_model.add_tensor(A_block, 0.8 * 2048 * 4096); //6.7
    cache_model.add_tensor(B1_block, 4096 * 1024); //4
    cache_model.add_tensor(C1_block, 0); // 4.2
    // gemm 2 tensors
    cache_model.add_tensor(B2_block, 0.5 * 4096 * 2048); // 4.2
    cache_model.add_tensor(C2_block, 0); // 8.3
    Utils::print("import from interlayer cache\n");
    //cache_model.cache_status();
    // gemm1 config
    LayerConfig gemm1;
    gemm1.name = "gemm1";
    gemm1.tensor["A"] = A_block;
    gemm1.tensor["B1"] = B1_block;
    gemm1.tensor["C1"] = C1_block;
    gemm1.tile_shape["A"].resize(2);
    gemm1.tile_shape["A"] << 128, 64;
    gemm1.tile_shape["B1"].resize(2);
    gemm1.tile_shape["B1"] << 64, 256;
    gemm1.tile_shape["C1"].resize(2);
    gemm1.tile_shape["C1"] << 128, 256;
    // gemm 2 config
    LayerConfig gemm2;
    gemm2.name = "gemm2";
    gemm2.tensor["A"] = A_block;
    gemm2.tensor["B2"] = B2_block;
    gemm2.tensor["C2"] = C2_block;
    gemm2.tile_shape["A"].resize(2);
    gemm2.tile_shape["A"] << 256, 64;
    gemm2.tile_shape["B2"].resize(2);
    gemm2.tile_shape["B2"] << 64, 256;
    gemm2.tile_shape["C2"].resize(2);
    gemm2.tile_shape["C2"] << 256, 256;
    Utils::print("kernel init\n");
    Kernel kernel(&cache_model, gemm1, gemm2);
    // kernel.device_code();
    cache_model.cache_status();
    return 0;
}